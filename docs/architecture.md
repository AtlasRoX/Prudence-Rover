# PRUDENCE architecture

This page explains how the QNX side is put together: the processes, how they
talk, what each one is trusted with, and what happens when something fails.
The [README](../README.md) has the overview and build steps.

![PRUDENCE architecture: the untrusted AI on the left, the trusted core in the centre, the simulator and the supervisor on the right, and what the QNX kernel enforces at the bottom.](architecture.png)

The image is drawn from `docs/design/architecture.html` (render it in a
browser at 1600 x 900).

## 1. Processes

Six programs run on QNX. The supervisor starts the other five and watches
them. The operator tools (`modelctl`, `bbdump`, `roverwatch`, `mapdump`) and
the test tools (`rt_probe`, `cpuhog`) are not part of the running system.

| process | trust | uid | secpol type | priority (`SCHED_FIFO`) | job | source |
|---|---|---|---|---|---|---|
| `supervisor` | trusted | root | `prudence_supervisor_t` | 72 | spawns, watches and restarts the others; latches the e-stop; AI firewall; model signatures | `qnx/src/supervisor/supervisor.c` |
| `motor_rm` | trusted | root | `prudence_motor_t` | 70 | resource manager `/dev/rover/motor`: the only way to the wheels; dead-man timer | `qnx/src/motor_rm/motor_rm.c` |
| `verifier` control thread | trusted | root | `prudence_verifier_t` | 68 | 100 Hz loop: picks the trajectory, runs the stop gates and monitors, writes the motor | `qnx/src/verifier/verifier.c` |
| `rover_io` | trusted | root | `prudence_rover_io_t` | 66 | TCP link to the simulator (the "hardware"); checks every frame; `/dev/rover/status` | `qnx/src/rover_io/rover_io.c` |
| `perception` | trusted | root | `prudence_perception_t` | 64 | depth scans to the elevation map | `qnx/src/perception/perception.c` |
| `verifier` planner thread | trusted | root | (verifier) | 20 | A* route candidates every 500 ms, each one verified | `verifier.c` |
| `supervisor` black-box writer | trusted | root | (supervisor) | 11 | saves the flight recorder to disk after an e-stop | `supervisor.c` |
| `verifier` AI thread | trusted code, untrusted input | root | (verifier) | 10 | receives AI proposals, checks the message, then the path | `verifier.c` |
| `ai_planner` | **untrusted** | **1000** | **`prudence_ai_t`** | **10** (capped at 15) | neural network that suggests paths | `qnx/src/ai_planner/ai_planner.c` |

Every trusted thread that must keep time runs above 63. On the hardened image,
`procnto -P16` limits processes without the `PRIORITY` ability to 1 to 15, so
the AI cannot get near them even if it tries. The verifier's AI thread runs at
the AI's own priority. A flood of proposals therefore only competes with the
AI itself, never with the control loop, the motor or the sensors. Writing a
black box to disk runs at 11, below all control work.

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
    participant C as verifier control (68)
    participant M as motor_rm (70)
    participant IO as rover_io (66)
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
the same `vf_check()`. Of those that pass, it drives the one with the lowest
score:

```
score = Wh x (1 + risk) x wear factor + 0.04 Wh/m x length
```

`Wh` is the forecast energy, `risk` the route's terrain risk, and the wear
factor grows with sharp gravel when the wheels are already worn. The distance
term breaks near-ties toward the shorter route. The planner switches away from
the current route only if a new one scores at least 7% better, so the rover
does not flip between routes. A new route that starts behind the rover (more
than 90° off its heading) must score 25% better: taking it means turning on
the spot and driving back over ground just crossed.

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
| AI raises a thread above its priority | `supervisor` priority firewall (every 20 ms, `DCMD_PROC_TIDSTATUS`) | 20 ms | AI killed, black box saved, restarted after a 3 s quarantine. On the hardened image the kernel caps it at 15 first |
| AI uses more than 80% of a CPU for 2 s | `supervisor` CPU budget (`clock_getcpuclockid()`) | 2 s | the same |
| AI tries to open the motor, fork or `setuid(0)` | kernel: secpol (no `channel_connect` to `motor_rm`, no `spawn` or `setuid` abilities) | at once | `EPERM`; logged |
| a model file is unsigned or altered | `supervisor` (ECDSA P-256, `qcrypto`) | at load | refused; the running model stays |
| a signed model drives badly | `supervisor` probation (first 20 AI verdicts) | 20 paths | rolled back to the previous model |
| someone starts a binary that is not in the signed partition | kernel path trust (`procnto -qt`) | at `exec` | refused: `untrusted_exec` |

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

## 8. Hardening: what the kernel enforces

On the hardened image (`scripts/vm_build.sh` options in the
[README](../README.md#4-build-the-qnx-processes-and-the-vm-image)), the rules
above no longer depend only on PRUDENCE's own code.

* **Security policy.** Every process runs in its own secpol type. The
  supervisor starts each child with `secpol_posix_spawnattr_settypeid()`, and
  the AI also gets uid 1000 through `posix_spawnattr_setcred()`. The policy
  (`qnx/image/prudence.secpol`) lists what each type may do: which channels
  it may connect to, which paths it may attach, which abilities it has. The
  AI type has `nonroot`, `prot_exec` and `map_fixed`, and may connect only to
  the system logger, the supervisor and the verifier. Its `open()` on
  `/dev/rover/motor` fails in the kernel before `motor_rm` sees it.
* **How the policy was made.** An image built with `--secpol=open` runs
  `secpolgenerate`, which records every permission the system uses.
  `scripts/vm_secpol_harvest.sh` copies the result off, the PRUDENCE rules
  were written by hand from it, and `scripts/secpol_merge.py` combines them
  with the system's rules into `qnx/image/policy.secpol`. The PRUDENCE types
  are declared `restricted`, so learning mode cannot grant them anything new.
  This mattered: in an early test with an unrestricted type, open mode gave
  the AI every ability. It called `setuid(0)`, and its CPU hog froze the VM.
* **Signed, read-only system partition.** The binaries live in `/system`, a
  QNX Trusted Disk partition signed at build time. `procnto -qt` (path trust)
  only lets restricted types run code from trusted paths. A copy of the
  supervisor in `/data` cannot start: `on: Operation not permitted`.
* **Priority cap.** `procnto -P16`: without the `PRIORITY` ability, a process
  can use priorities 1 to 15 only. The supervisor's firewall is the second
  line: it kills an AI thread that is above 10 at all.

## 9. AI model updates

The AI's weights can be replaced while the rover runs, as a model update from
the ground would be.

1. `qnx/tools/mkmodel` writes a model file (`.pmdl`), and
   `scripts/model_sign.sh` signs it (ECDSA P-256 over SHA-256). The private
   key never leaves the build machine. The public key is compiled into the
   supervisor.
2. `modelctl load FILE` asks the supervisor to load it. The supervisor checks
   the signature with `qcrypto`, publishes the weights read-only in shared
   memory, and the AI picks them up.
3. The new model is on probation for its first 20 AI paths. If the verifier
   rejects more than the normal rate plus 20 points (at least 35%), the
   supervisor rolls back to the previous model on its own.
4. `modelctl rollback` and `modelctl status` are there for the operator.

A model can make the AI worse, but never unsafe: every path it proposes
still goes through `vf_check()`.

## 10. Evidence: black box, telemetry, trace, logs

* **Black box.** The verifier writes one record per control cycle (pose,
  tilt, measured and commanded speed, slip, battery, AI verdict counts,
  navigation state, path source, period error) into the shared ring
  `/prudence_blackbox`
  (1024 records, 10.24 s). After an e-stop, a crash or a kill, the supervisor
  saves it to `/data/prudence/blackbox/bb_NNNN.pbb` (the newest 20 are kept).
  `bbdump -s` prints a summary, and `bbdump` without `-s` prints CSV.
* **Telemetry.** `rover_io` serves `/dev/rover/status` as a resource manager
  with `ionotify` support. `roverwatch` blocks in `select()` until values
  change. Any user can read it, and none can write.
* **Trace.** PRUDENCE inserts `TraceEvent()` user events: control tick begin
  and end, AI proposal and verdict, AI inference, planning, motor command,
  e-stop. `scripts/qnx_trace.sh` records them with `tracelogger`, together
  with every kernel event. The resulting `.kev` file opens in the Momentics
  System Profiler. The script also draws a timeline (`scripts/trace_timeline.py`).
* **Logs.** Each process writes to its own `slog2` buffer (`slog2info -b
  supervisor`), so the logs survive a crash of the process that wrote them.
