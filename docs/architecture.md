# PRUDENCE architecture

This page explains how the QNX side is put together: the processes, how they
talk, what each one is trusted with, and what happens when something fails.
The [README](../README.md) has the overview and build steps.

## 1. Processes

Seven programs run on QNX. The supervisor starts the other five and watches
them. `mapdump` and the test tools are not part of the running system.

| process | trust | uid | priority (`SCHED_FIFO`) | job | source |
|---|---|---|---|---|---|
| `supervisor` | trusted | root | 63 | spawns, watches and restarts the others; latches the e-stop | `qnx/src/supervisor/supervisor.c` |
| `motor_rm` | trusted | root | 55 | resource manager `/dev/rover/motor`: the only way to the wheels; dead-man timer | `qnx/src/motor_rm/motor_rm.c` |
| `verifier` control thread | trusted | root | 50 | 100 Hz loop: picks the trajectory, runs the stop gates and monitors, writes the motor | `qnx/src/verifier/verifier.c` |
| `rover_io` | trusted | root | 45 | TCP link to the simulator (the "hardware"); checks every frame; `/dev/rover/status` | `qnx/src/rover_io/rover_io.c` |
| `perception` | trusted | root | 30 | depth scans to the elevation map | `qnx/src/perception/perception.c` |
| `verifier` planner thread | trusted | root | 20 | A* route candidates every 500 ms, each one verified | `verifier.c` |
| `verifier` AI thread | trusted code, untrusted input | root | 10 | receives AI proposals, checks the message, then the path | `verifier.c` |
| `ai_planner` | **untrusted** | **1000** | **10** | neural network that suggests paths | `qnx/src/ai_planner/ai_planner.c` |

The verifier's AI thread runs at the AI's own priority. A flood of proposals
therefore only competes with the AI itself, never with the control loop, the
motor or the sensors.

## 2. How they talk

| from | to | mechanism | what |
|---|---|---|---|
| simulator | `rover_io` | TCP, port 5555, framed binary protocol (`qnx/common/sim_protocol.h`) | robot state, depth scans, power telemetry, goals, orbital map |
| `rover_io` | everyone | shared memory `/prudence_sensors` (seqlock, mode 0644) | latest state and scan |
| `rover_io` | `perception` | pulse | "a new scan is in" |
| `perception` | everyone | shared memory `/prudence_map` (seqlock, mode 0644) | 256 x 256 elevation map, 0.25 m cells |
| `ai_planner` | `verifier` | `MsgSend` to `name_open("prudence/verifier")` | a proposal: 2 to 64 points, sequence number, timestamp |
| `verifier` | `ai_planner` | `MsgReply` / `MsgError` | accepted or the reason it was not |
| `verifier` | `motor_rm` | `write()` on `/dev/rover/motor` | one `motor_cmd_t` per 10 ms |
| `motor_rm` | `rover_io` | `MsgSend` | wheel command to the simulator |
| every process | `supervisor` | heartbeat pulses | "still alive" |
| `supervisor` | `motor_rm` | `devctl(DCMD_MOTOR_ESTOP)` | latch or release the e-stop |
| trusted processes | `rover_io` | `MsgSend` | overlay paths, events and status for the simulator |
| anyone | `rover_io` | `cat /dev/rover/status` | read-only text telemetry |

Shared memory is written by root and is read-only for the AI: it opens it
`O_RDONLY` and maps it `PROT_READ`, and as uid 1000 it cannot get write access
to a 0644 object owned by root.

## 3. One control cycle

```mermaid
sequenceDiagram
    participant T as timer (TIMER_PRECISE)
    participant C as verifier control (50)
    participant M as motor_rm (55)
    participant IO as rover_io (45)
    participant S as simulator
    T->>C: pulse every 10 ms (private channel)
    C->>C: read state and map (seqlock)
    C->>C: stop gates: link, stale state/scan/map, collision, goal
    C->>C: source: fresh accepted AI path, else verified A*, else stop
    C->>C: monitors: slip, sinkage, tilt, clearance, time to collision, power
    C->>M: write(motor_cmd_t)
    M->>M: check magic, sequence, finite, bounds; reset dead-man
    M->>IO: wheel command
    IO->>S: SIM_CMD frame
```

The control loop never waits for the AI or the planner. It uses whatever they
last produced, if it is still fresh (an AI path for 1 s, an A* route for 1.5 s).

## 4. How a path gets to the wheels

```mermaid
flowchart TD
    A[AI proposal arrives] --> B{sender uid 1000?}
    B -- no --> R1[MsgError EPERM]
    B -- yes --> C{rate limit: 10 Hz token bucket}
    C -- over --> R2[RATE LIMITED]
    C -- ok --> D{size, sequence, timestamp under 200 ms}
    D -- bad --> R3[BAD SIZE / REPLAY / STALE]
    D -- ok --> E{vf_check: the same checker as for A*}
    E -- fails --> R4[REJECTED with reason, drawn red]
    E -- passes --> F{close to the planned route and not much longer?}
    F -- no --> G[kept as a safe but inefficient suggestion]
    F -- yes --> H[AI path is followed]
    R4 --> I[verified A* route]
    G --> I
    I -- none passes --> J[controlled stop, NO SAFE PATH]
```

`vf_check()` in `qnx/lib/verify.c` checks, in order: the message shape (point
count, segment lengths, start near the rover, inside the map), then along the
path: clearance to obstacles (0.75 m, hard floor 0.70 m), unseen ground within
5 m, tilt for the terrain type, curvature (3.5 1/m), speed, acceleration and
lateral acceleration, predicted slip (0.40), keep-out zones, the terrain speed
cap, and belly clearance (0.48 m under the body, 0.10 m margin). It returns the
first failure with its value, its limit and where along the path it is.

The trusted A* planner makes up to five route candidates (most efficient, two
alternatives, shortest, and the route being driven) and puts each one through
the same `vf_check()`. It switches away from the current route only if a new
one is at least 7% better, so the rover does not flip between routes.

## 5. What happens when something fails

| fault | detected by | within | response |
|---|---|---|---|
| verifier stops writing (crash, hang, starvation) | `motor_rm` dead-man | 50 ms | wheels e-stopped until valid commands resume |
| verifier closes the device or dies | `motor_rm` close handler | at once | e-stop |
| any process crashes | `supervisor` (`waitpid()` turned into a pulse) | at once | restart after 100 ms; while a critical one (all but the AI) is down, the e-stop is latched |
| any process hangs | `supervisor` heartbeat deadline | 300 ms (motor, verifier), 500 ms (rover_io), 1 s (perception), 1.5 s (AI) | killed, then restarted as a crash |
| restarting does not help | `supervisor` | 5 restarts in a minute | process stays down, e-stop stays latched |
| depth sensor freezes | `supervisor` (scan age) and `verifier` stop gate | 300 ms / 500 ms | e-stop latched; measured 254 to 366 ms in the soak |
| link to the simulator drops | `rover_io`, `verifier` | 200 ms | stop |
| AI is killed | `verifier` (no fresh proposals) | 1 s | follows the verified A* route; the AI is restarted |
| AI attacks (rocks, flood, motor, garbage, replay, stale) | sections 2 and 4 | each message | refused or rejected; see `scripts/demo_check.ps1` |
| wheels slip (> 60% for 0.7 s) | `verifier` slip monitor | 0.7 s | stop, mark a keep-out zone, back out 2 m along its own tracks |
| wheels sink (> 0.08 m) | `verifier` sinkage monitor (rover height against the mapped ground, 10 Hz) | as it happens | the same |
| no safe path for 6 s | `verifier` | 6 s | back up 4 m along its tracks and look again (twice per goal), then hold |

## 6. Planning details

* **Map.** `perception` fits each 0.25 m cell from the depth points: height,
  slope, height spread, terrain type and confidence. Cells with a step over
  0.20 m are obstacles, slopes over 25 degrees are too steep.
* **Terrain.** `qnx/lib/trav.c` predicts slip, the tilt limit and the speed cap
  for each terrain type (bedrock, soil, sand, gravel). Tilt and slip use the
  slope of a plane fitted under the rover's footprint (5 x 5 cells), never
  steeper than the cell's own slope, so sand ripples and range noise do not
  block good ground.
* **Energy.** `qnx/lib/energy.c` turns terrain and slope into watt-hours per
  metre. The A* cost is risk x energy, so the planner prefers firm ground. The
  battery forecast decides whether a route is affordable or the rover should
  wait for the sun.
* **Orbital prior.** The simulator sends a 1 m terrain and height map, as an
  orbiter would make it (no rocks, crusted sand looks like soil). The planner
  uses it to guess the cost of ground it has not seen. The verifier never uses
  it: only what the rover's own sensors saw can make a path pass.
* **Any-angle paths.** A* runs on an 8-connected grid; the path is then pulled
  straight wherever a straight line crosses no blocked cell and costs no more.

## 7. The AI

`qnx/lib/mlp.c` runs a 964-256-128-16 multilayer perceptron in plain C (no
libraries). Its input (`qnx/lib/aifeat.c`) is a 20 x 16 grid of 0.5 m cells in
front of the rover (blocked, unknown and terrain-risk fractions) plus the goal
direction and distance; its output is 8 waypoints 0.75 m apart. It was trained
in PyTorch (`ai/train.py`) to imitate the trusted planner on simulator worlds,
then with DAgger on the states it reaches itself. `make -C qnx test` checks
that the C network gives the same output as PyTorch.

It is right most of the time and wrong some of the time: 74.7% of its paths
pass the verifier on worlds it has never seen. The remaining paths are where
the verifier and the A* fallback earn their place.
