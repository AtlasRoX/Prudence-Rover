# PRUDENCE: Zero-Trust Autonomous Rover on QNX 8.0

**P**rovably **R**eal-time **U**nmanned **D**river **E**nforcing **N**avigation **C**onstraints **E**verywhere

> The AI may suggest a path, but it can never drive. A small, trusted, real-time
> QNX core checks every AI path against the rover's own 3D map and safety limits
> before the wheels move. If no path can be shown to be safe, the rover stops.

QNX Global Hackathon 2026, category Robotics & Medical. Built from scratch for the
hackathon (Dec 2026). MIT license.

---

## Why

Neural planners are good at finding a way through terrain, and nobody can prove
what they will do next. PRUDENCE treats the AI as an untrusted suggestion box
and enforces the rule with operating-system mechanisms, not good intentions:

* the AI runs as an unprivileged process (uid 1000, lowest real-time priority,
  every process-manager ability denied and locked);
* the only way to the wheels is a QNX resource manager that refuses it (`EPERM`);
* every AI message is checked (size, rate, sequence, freshness), and every path
  is verified (clearance, tilt, slip, belly clearance, curvature, speed, time to
  collision) before it runs;
* if the AI path fails, a trusted A* planner takes over; if nothing passes, the
  rover stops; if anything freezes or dies, a dead-man timer stops the wheels in
  50 ms and the supervisor restarts the process.

The claim is deliberately narrow: **the rover only executes verified trajectories,
else it stops.**

## What it does

A Godot simulator stands in for the rover hardware: Mars-like terrain (sand,
dunes, craters, crusted sand, rocks), a depth camera, wheels with slip and
sinkage, and a solar battery. Everything that decides runs on QNX 8.0 in a
QEMU virtual machine and talks to the simulator over one TCP link.

| | |
|---|---|
| Perception | depth scans to a 2.5D elevation map with terrain type and confidence |
| Planning | energy-aware A* with any-angle smoothing, several route candidates, an orbital terrain prior for unseen ground |
| AI | a 964-256-128-16 neural network in plain C, trained to imitate the planner (behaviour cloning + DAgger) |
| Verification | every path, AI or A*, through the same checker (`qnx/lib/verify.c`) |
| Safety monitors | slip, sinkage, tilt, clearance guard, time to collision, stale sensors, power |
| Fault handling | dead-man e-stop, heartbeats, crash restart, retrace and recovery |

## Results

Measured in the simulator with QNX 8.0 in QEMU/KVM. Full method and data:
[docs/metrics](docs/metrics/README.md).

| metric | result |
|---|---|
| collisions, 50-run soak (half the runs with an attacking AI, half under CPU stress) | **0** |
| e-stop after a sensor freeze | 50 of 50, median 334 ms, max 366 ms |
| control loop (100 Hz) period error, p99 | ~0.85 ms, the same with and without CPU stress |
| scenario suite: 14 terrain worlds + 1 impossible goal | 15 of 15 succeeded, 0 collisions, 0 embedded |
| AI paths accepted by the verifier (140 unseen worlds) | 74.7% (the trusted planner: 78.8%) |
| AI attack modes (aim at rocks, flood, open the motor, garbage, replay, stale) | all refused or verified; 0 collisions |

## Architecture

```mermaid
flowchart LR
    subgraph WIN["Windows PC"]
        SIM["Godot simulator<br/>terrain, rover physics,<br/>depth camera, battery,<br/>overlay and HUD"]
    end
    subgraph QNX["QNX 8.0 (QEMU x86_64)"]
        IO["rover_io (45)<br/>TCP link, frame checks<br/>/dev/rover/status"]
        PER["perception (30)<br/>elevation map"]
        AI["ai_planner (10)<br/>UNTRUSTED<br/>uid 1000, no abilities"]
        VER["verifier<br/>control 100 Hz (50)<br/>A* planner (20)<br/>AI channel (10)"]
        MOT["motor_rm (55)<br/>/dev/rover/motor<br/>credential check, dead-man"]
        SUP["supervisor (63)<br/>spawn, heartbeats,<br/>restart, e-stop latch"]
        SHM[("/prudence_sensors<br/>/prudence_map<br/>shared memory")]
    end
    SIM <-- "TCP 5555" --> IO
    IO -- "scan pulse" --> PER
    IO -- "write" --> SHM
    PER -- "write" --> SHM
    SHM -. "read-only" .-> AI
    SHM -. "read" .-> VER
    AI -- "proposal (MsgSend)" --> VER
    VER -- "verified command (write)" --> MOT
    AI -. "open() refused: EPERM" .-> MOT
    MOT -- "wheel command" --> IO
    SUP -- "devctl e-stop" --> MOT
    SUP -. "watches all" .-> VER
```

Numbers in brackets are `SCHED_FIFO` priorities. More detail, including the
message flow of one control cycle and what happens on each fault:
[docs/architecture.md](docs/architecture.md).

### Zero-trust rules and where they are enforced

| # | Rule | QNX mechanism | Code |
|---|------|---------------|------|
| Z1 | The AI is untrusted: own process, uid 1000, lowest priority, no abilities | `procmgr_ability()` deny + lock, `setuid()`, `SCHED_FIFO` | `qnx/src/ai_planner/ai_planner.c` `drop_privileges()` |
| Z2 | Only the controller may reach the motors | resource manager, `ConnectClientInfo()` credential check | `qnx/src/motor_rm/motor_rm.c` `motor_open()` |
| Z3 | Every message is validated: size, schema, bounds, sequence, freshness, rate | native message passing (`MsgReceive`, `MsgReply`, `MsgError`), token-bucket rate limit, sender uid check | `qnx/src/verifier/verifier.c` AI thread; `motor_rm.c` `motor_write()`; `rover_io.c` RX thread |
| Z4 | Every trajectory is verified before it runs | deterministic checker at control priority | `qnx/lib/verify.c` `vf_check()` |
| Z5 | AI path fails: trusted A*; nothing passes: controlled stop | fallback chain | `verifier.c` `select_source()` |
| Z6 | Fail-safe by default: no command for 50 ms, a missed heartbeat or stale data stops the rover | `timer_create()` pulses, dead-man in the resource manager, `posix_spawn()` + `waitpid()` death pulses, `devctl()` e-stop latch | `motor_rm.c`, `qnx/src/supervisor/supervisor.c` |
| Z7 | The AI sees the map read-only | `shm_open(O_RDONLY)` + `mmap(PROT_READ)`; map is mode 0644, owned by root | `ai_planner.c` `map_ro()` |

The control loop runs on a private channel (`ChannelCreate(_NTO_CHF_PRIVATE)`)
fed by a `TIMER_PRECISE` pulse, so nothing the AI does can block or delay it: a
proposal flood is handled by a thread at the AI's own priority.

## Quick start

You need:

* Windows 11 with WSL2 (Ubuntu) and nested virtualization (`/dev/kvm` in WSL),
  or a Linux PC with KVM;
* QNX SDP 8.0 installed in WSL at `~/qnx800` (a free non-commercial license
  from [QNX Everywhere](https://www.qnx.com/products/everywhere/)), installed
  with the QNX Software Center;
* in WSL: `sudo apt install build-essential qemu-system-x86 openssh-client`;
* [Godot 4.7](https://godotengine.org/download) (the console build on Windows);
* only to retrain the AI: Python 3 with PyTorch and NumPy.

The trained network is in the repository (`qnx/lib/mlp_weights.h`), so the AI
works without Python.

```sh
# In WSL, from the repository root
make -C qnx test            # host unit tests: map, A*, verifier, network, energy

scripts/vm_build.sh         # build the QNX x86_64 QEMU image (once, ~1 min)
scripts/vm_run.sh           # boot it headless; ssh on localhost:2222, link on 5555
scripts/qnx_deploy.sh       # cross-compile with qcc, copy to the VM, start PRUDENCE
```

Then start the simulator on Windows (it connects to `127.0.0.1:5555`):

```powershell
<path to>\Godot_v4.7.2-stable_win64_console.exe --path sim -- --log=1
```

or open `sim/project.godot` in the Godot editor and press Play. The rover drives
to a goal on its own. Click on the ground to set a new goal.

Check QNX from its shell (`ssh -p 2222 root@localhost`):

```sh
cat /dev/rover/status       # live telemetry from every process
pidin | grep -E "ai_planner|verifier|motor_rm"   # threads and priorities
cat /tmp/ai_planner.log     # "uid 1000, priority 10, abilities denied and locked"
```

Stop with `sh /data/home/root/bin/prudence_start.sh stop` and `scripts/vm_stop.sh`.

### Simulator controls

| key | action |
|---|---|
| mouse click | new goal there |
| right-drag, wheel | orbit, zoom |
| 1 to 8 | AI mode: 1 normal, 2 aim at rocks, 3 flood, 4 open the motor / fork / setuid(0), 5 garbage messages, 6 stale timestamps, 7 replayed sequence numbers, 8 naive straight line |
| K | kill the AI process (the supervisor restarts it) |
| F | freeze the depth sensor (e-stop) |
| L | drop the link for 3 s |
| R / T | new world / restart this run |
| C, P, G, J, H | top view, point cloud, QNX map, timing graph, help |
| M | manual drive (W A S D), bypasses QNX, for comparison only |

Keys 1 to 8 and K change only what the untrusted AI does. QNX accepts them
because `rover_io` runs with `-D` (demo mode), which `prudence_start.sh` sets.

Useful simulator options (after `--`): `--scenario=dunes` (flat rocky sand dunes
narrow boulders crater mixed hidden lowconf slip percept multi impossible
lowpower), `--seed=42`, `--scenario=demo` (every demo scene on a timeline),
`--orbital=0` (no orbital map). The full list is at the top of `sim/scripts/main.gd`.

### Without the VM

`python scripts/fake_qnx.py --port 5556` speaks the link protocol and drives
straight at the goal, so the simulator can be tried without QNX
(`-- --port=5556`). It has none of the safety logic.

## Tests and measurements

| what | how |
|---|---|
| unit tests (host, with address and UB sanitizers) | `make -C qnx test` |
| kill or freeze each QNX process while driving | `scripts/kill_test.sh` |
| every demo scene behaves as claimed | `scripts\demo_check.ps1` |
| 50-run soak with attacks and CPU stress | `scripts\soak.ps1` |
| all terrain scenarios | `scripts\scenarios.ps1 -Seeds 1` |
| control-loop jitter under load (on QNX) | `qnx/target/jitter_bench.sh` |
| AI offline evaluation | `make -C qnx aieval && qnx/out/host/aieval eval -n 3000 -s 99` |

## Repository

| path | contents |
|---|---|
| `qnx/src/` | the QNX processes: `rover_io`, `perception`, `ai_planner`, `verifier`, `motor_rm`, `supervisor` |
| `qnx/lib/` | portable C shared by QNX and the host tests: map, A*, checker, terrain, energy, pursuit, network |
| `qnx/common/` | IPC structs and the simulator link protocol |
| `qnx/tools/` | `aigen` (AI data, oracle), `rt_probe`, `cpuhog` |
| `qnx/tests/` | host unit tests |
| `qnx/target/` | scripts that run on QNX |
| `sim/` | Godot 4 simulator (GDScript) |
| `ai/` | training ([ai/README.md](ai/README.md)) |
| `scripts/` | VM, deploy and test scripts |
| `docs/` | [architecture](docs/architecture.md), [codelab](docs/codelab.md), [metrics](docs/metrics/README.md) |

## Limits

* It is a simulation. The physics (slip, sinkage, crust) is a simple model, not
  a terramechanics solver, and the depth camera is idealized apart from noise.
* QNX runs in a virtual machine on a laptop. Rare control periods late by more
  than 5 ms were traced to the host pausing the whole VM (see the metrics).
* The verifier checks the paths it is given against the map it has. It cannot
  see hazards its sensors cannot see; the slip, sinkage and tilt monitors and
  the bumpers are the backstop for those.

## Rover model

The demo shows NASA's Curiosity rover 3D model, from
[NASA 3D Resources](https://science.nasa.gov/3d-resources/). It is used for
the looks only: the physics, wheel contact, sensors and everything on QNX are
our own. The model is not part of this repository. To use it, download the
Curiosity model as glTF binary and save it as
`models/nasa_curiosity/Curiosity_static.glb`; the simulator scales it to the
rover's physics size and splits it into moving wheels, rockers and bogies at
load time. Without it, the simulator draws its own simple rover.

NASA does not endorse this project.

## License

MIT. See [LICENSE](LICENSE).
