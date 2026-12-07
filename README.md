# PRUDENCE: Zero-Trust Autonomous Rover on QNX 8.0

**P**rovably **R**eal-time **U**nmanned **D**river **E**nforcing **N**avigation **C**onstraints **E**verywhere

> The AI may suggest a path, but it can never drive. A small, trusted, real-time
> QNX core checks every AI path against the rover's own 3D map and safety limits
> before the wheels move. If no path can be shown to be safe, the rover stops.

QNX Global Hackathon 2026, category Robotics & Medical. Built from scratch for the
hackathon (Dec 2026). MIT license.

![The simulator during the demo, with the built-in rover model. The rover state is on the left and the QNX dashboard on the right. The AI's path toward a rock is red (rejected), and the verified A* fallback is amber.](docs/hud.png)

**Contents:** [Why](#why) ·
[What it does](#what-it-does) ·
[Results](#results) ·
[Architecture](#architecture) ·
[Run it](#run-it) ·
[Using the simulator](#using-the-simulator) ·
[On the QNX side](#on-the-qnx-side) ·
[Tests](#tests-and-measurements) ·
[Troubleshooting](#troubleshooting) ·
[Repository](#repository) ·
[Limits](#limits)

---

## Why

Neural planners are good at finding a way through terrain, and nobody can prove
what they will do next. PRUDENCE treats the AI as an untrusted suggestion box.
It enforces that rule with operating-system mechanisms, not good intentions:

* The AI runs as its own unprivileged process, at the lowest real-time
  priority. It has its own security-policy type, and no way to raise any of
  that.
* The only way to the wheels is a QNX resource manager. The kernel refuses the
  AI's connection to it before the manager even sees it.
* Every AI message is checked: size, rate, sequence and freshness.
* Every path is verified before it runs: clearance, tilt, slip, belly
  clearance, curvature, speed and time to collision.
* If the AI path fails, a trusted A* planner takes over. If nothing passes, the
  rover stops.
* If anything freezes or dies, a dead-man timer stops the wheels within 50 ms.
  The supervisor then restarts the process.

The claim is deliberately narrow: **the rover only executes verified
trajectories, else it stops.**

## What it does

A Godot simulator stands in for the rover hardware. It models Mars-like terrain
(sand, dunes, craters, crusted sand, rocks), a depth camera, wheels with slip
and sinkage, and a solar battery. Everything that makes a decision runs on QNX
8.0 in a QEMU virtual machine. QNX talks to the simulator over one TCP link.

| | |
|---|---|
| Perception | turns depth scans into a 2.5D elevation map, with terrain type and confidence |
| Planning | energy-aware A* with any-angle smoothing. It compares several route candidates on energy, distance and risk, and uses an orbital terrain prior for ground not yet seen |
| AI | a 964-256-128-16 neural network in plain C, trained to imitate the planner (behaviour cloning + DAgger) |
| Verification | every path, from the AI or from A*, goes through the same checker (`qnx/lib/verify.c`) |
| Safety monitors | slip, sinkage, tilt, clearance guard, time to collision, stale sensors, power |
| Fault handling | dead-man e-stop, heartbeats, crash restart, retrace and recovery |

### QNX 8.0 features used, and what each is for

| feature | QNX mechanism | why it matters beyond the demo |
|---|---|---|
| Least-privilege security policy | `secpol` types per process; `secpolgenerate` learned the rules, which were then curated (`qnx/image/prudence.secpol`) | Each process can do only what it needs. A compromised AI cannot open the motors, fork, `setuid(0)` or raise its priority. |
| Signed, read-only system partition | QNX Trusted Disk + `procnto -qt` path trust | Only code from the signed partition can run. A binary copied to `/data` is refused by the kernel (`untrusted_exec`). This closes the supply-chain gap. |
| CPU isolation for the AI | `procnto -P16` caps unprivileged priorities at 15. The supervisor's CPU firewall kills an AI that uses more than 80% of a CPU for 2 s, then quarantines it for 3 s | Mixed criticality: an untrusted workload can share the computer with the control loop without starving it. |
| Signed AI model hot-swap with rollback | ECDSA P-256 signatures checked with `qcrypto`. New models run on probation, and the supervisor rolls back a model that misbehaves | A model can be updated remotely, as in deep space, without a reboot. A bad or tampered model cannot take control. |
| Black box | 100 Hz ring buffer in the supervisor, saved to `/data/prudence/blackbox` on every e-stop | Anomaly forensics: what the rover sensed and commanded in the 10 s before a fault. |
| Telemetry publish/subscribe | `/dev/rover/status` resource manager with `ionotify` (`roverwatch`) | Science instruments or a ground link can follow the rover with no path to its controls. |
| System Profiler trace | `TraceEvent()` user events + `tracelogger` (`scripts/qnx_trace.sh`) | Timing evidence for certification: every control tick, AI proposal and verdict, on a real kernel timeline. |
| Structured logging | `slog2` buffers per process (`slog2info`) | Engineering logs that survive a process crash. |
| Message passing, pulses, timers | `MsgSend`/`MsgReceive`, `TIMER_PRECISE` pulses, private channels | A deterministic 100 Hz control loop that nothing the AI does can block. |

## Results

Measured in the simulator with QNX 8.0 in QEMU/KVM. Full method and data:
[docs/metrics](docs/metrics/README.md).

| metric | result |
|---|---|
| collisions, 50-run soak (half the runs with an attacking AI, half under CPU stress) | **0** |
| e-stop after a sensor freeze | 50 of 50, median 334 ms, max 366 ms |
| control loop (100 Hz) period error, p99 | ~0.85 ms, the same with and without CPU stress |
| control loop on the hardened image (security policy, path trust, `-P16`) | p99 0.78 to 0.90 ms |
| scenario suite: 14 terrain worlds + 1 impossible goal | 15 of 15 succeeded, 0 collisions, 0 embedded |
| AI paths accepted by the verifier (140 unseen worlds) | 74.7% (the trusted planner: 78.8%) |
| AI attack modes (aim at rocks, flood, open the motor, garbage, replay, stale, CPU hog) | all refused or verified; 0 collisions |
| demo checklist (`scripts\demo_check.ps1`) on the hardened image | 13 of 13 |

## Architecture

```mermaid
flowchart LR
    subgraph WIN["Windows PC"]
        SIM["Godot simulator<br/>terrain, rover physics,<br/>depth camera, battery,<br/>overlay and HUD"]
    end
    subgraph QNX["QNX 8.0 (QEMU x86_64), signed /system partition"]
        IO["rover_io (66)<br/>TCP link, frame checks<br/>/dev/rover/status"]
        PER["perception (64)<br/>elevation map"]
        AI["ai_planner (10)<br/>UNTRUSTED, uid 1000<br/>secpol prudence_ai_t"]
        VER["verifier<br/>control 100 Hz (68)<br/>A* planner (20)<br/>AI channel (10)"]
        MOT["motor_rm (70)<br/>/dev/rover/motor<br/>credential check, dead-man"]
        SUP["supervisor (72)<br/>spawn, heartbeats, restart,<br/>e-stop latch, CPU firewall,<br/>model signatures, black box (11)"]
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
    AI -. "connect refused by the kernel (secpol)" .-> MOT
    MOT -- "wheel command" --> IO
    SUP -- "devctl e-stop" --> MOT
    SUP -. "watches all" .-> VER
```

Numbers in brackets are `SCHED_FIFO` priorities. The supervisor and every
process except the AI run above 63, which needs the `PRIORITY` ability. The AI
is capped at 15 by `procnto -P16`, so it cannot climb near them. For more
detail, including the message flow of one control cycle and what happens on
each fault, see [docs/architecture.md](docs/architecture.md).

### Zero-trust rules and where they are enforced

| # | Rule | QNX mechanism | Code |
|---|------|---------------|------|
| Z1 | The AI is untrusted: own process, uid 1000, lowest priority, no abilities | spawned with `posix_spawnattr_setcred()` into secpol type `prudence_ai_t`; `procmgr_ability()` deny + lock; `SCHED_FIFO` 10; `procnto -P16` | `supervisor.c` `start_proc()`, `ai_planner.c` `drop_privileges()`, `qnx/image/prudence.secpol` |
| Z2 | Only the controller may reach the motors | secpol `channel_connect` rules (the AI type has none for `motor_rm`); resource manager with a `ConnectClientInfo()` credential check | `qnx/image/prudence.secpol`, `motor_rm.c` `motor_open()` |
| Z3 | Every message is validated: size, schema, bounds, sequence, freshness, rate | native message passing (`MsgReceive`, `MsgReply`, `MsgError`), token-bucket rate limit, sender uid check | `verifier.c` AI thread; `motor_rm.c` `motor_write()`; `rover_io.c` RX thread |
| Z4 | Every trajectory is verified before it runs | deterministic checker at control priority | `qnx/lib/verify.c` `vf_check()` |
| Z5 | AI path fails: trusted A*; nothing passes: controlled stop | fallback chain | `verifier.c` `select_source()` |
| Z6 | Fail-safe by default: no command for 50 ms, a missed heartbeat or stale data stops the rover | `timer_create()` pulses, dead-man in the resource manager, `posix_spawn()` + `waitpid()` death pulses, `devctl()` e-stop latch | `motor_rm.c`, `supervisor.c` |
| Z7 | The AI sees the map read-only | `shm_open(O_RDONLY)` + `mmap(PROT_READ)`; the map is mode 0644, owned by root | `ai_planner.c` `map_ro()` |
| Z8 | Only signed code runs | QNX Trusted Disk `/system` partition, `procnto -qt` path trust; restricted types lack `untrusted_exec` | `qnx/image/opt_prudence_bin`, `scripts/vm_build.sh` |
| Z9 | Only signed AI models load, and a bad one is rolled back | ECDSA P-256 via `qcrypto`; probation on verifier reject rate | `supervisor.c`, `qnx/tools/modelctl.c` |
| Z10 | The AI cannot starve the control loop | priority cap (`-P16`), the supervisor's thread-priority and CPU-budget firewall, quarantine | `supervisor.c` `ai_watch_prio()` |

The control loop runs on a private channel (`ChannelCreate(_NTO_CHF_PRIVATE)`)
fed by a `TIMER_PRECISE` pulse, so nothing the AI does can block or delay it.
A proposal flood is handled by a thread at the AI's own priority.

---

## Run it

The steps below take a fresh clone to a driving rover. Steps 1 to 3 are done
once.

### What you need

* A PC with hardware virtualization and about 4 GB of free RAM:
  * either Windows 11 with WSL2 (Ubuntu),
  * or a Linux PC with KVM. On Linux, run the Windows steps natively and use
    the Linux build of Godot.
* A free QNX account and a non-commercial QNX SDP 8.0 license from
  [QNX Everywhere](https://www.qnx.com/products/everywhere/).
* [Godot 4.7](https://godotengine.org/download) (on Windows:
  `winget install GodotEngine.GodotEngine`).
* Only to retrain the AI: Python 3 with PyTorch and NumPy. The trained network
  is in the repository (`qnx/lib/mlp_weights.h`), so the AI works without
  Python.

### 1. WSL2 with KVM (Windows only)

QNX runs in QEMU with KVM inside WSL, so WSL needs nested virtualization.

1. In `%UserProfile%\.wslconfig`, add:

   ```ini
   [wsl2]
   nestedVirtualization=true
   ```

2. Run `wsl --shutdown`, then open Ubuntu again.

3. In WSL, install the tools and check that KVM is there:

   ```sh
   sudo apt install build-essential qemu-system-x86 openssh-client openssl git
   ls -l /dev/kvm                       # must exist
   sudo usermod -aG kvm $USER           # then log out of WSL and back in
   ```

### 2. QNX SDP 8.0

1. Download the QNX Software Center for Linux (`qnx-setup-*.run`) from your
   myQNX account.
2. Run it in WSL and sign in.
3. Add your license key and install **QNX SDP 8.0** to `~/qnx800`.

The scripts source `~/qnx800/qnxsdp-env.sh` themselves. Your license key is
personal: keep it out of the repository, logs and screenshots.

### 3. Clone, test, and make a model-signing key

In WSL:

```sh
git clone https://github.com/AtlasRoX/Prudence-Rover.git
cd Prudence-Rover
make -C qnx test             # host unit tests: map, A*, verifier, network, energy
```

The supervisor only loads AI models signed with the private key that matches
`qnx/keys/model_sign_pub.pem`. That private key is not in the repository.
Make your own pair, and the supervisor will be built with your public key:

```sh
mkdir -p ~/.prudence && chmod 700 ~/.prudence
openssl ecparam -name prime256v1 -genkey -noout -out ~/.prudence/model_sign.key
openssl ec -in ~/.prudence/model_sign.key -pubout -out qnx/keys/model_sign_pub.pem
```

Without this step everything else still works: the AI runs its built-in
network, and only the model hot-swap demo is unavailable.

### 4. Build the QNX processes and the VM image

Keep the VM on the WSL file system: the default is `~/prudence-vm`, or set
`PRUDENCE_VM_DIR`. There are two kinds of image.

**Hardened image (the full system).** PRUDENCE is built into a signed,
read-only `/system` partition, with the security policy, path trust and the
priority cap. Build the binaries **before** the image, because the image
contains them:

```sh
source ~/qnx800/qnxsdp-env.sh
make -C qnx all models       # QNX binaries (qcc) + signed AI models
scripts/vm_build.sh --prudence-prio=16 --secpol=open \
    --policy=local/prudence.secpol --prudence-secpol=yes \
    --prudence-bin=local/prudence --pathtrust=yes --qtd=yes
```

**Development image (simpler, for changing code).** PRUDENCE runs from
`/data` and has none of the hardening above:

```sh
scripts/vm_build.sh
```

`mkqnximage` remembers the options in the VM directory, so later rebuilds keep
them. To go back from hardened to development, rebuild with
`--prudence-prio=no --prudence-secpol=no --prudence-bin=no --pathtrust=no --qtd=no --secpol=no --policy=no`.

### 5. Boot the VM and start PRUDENCE

```sh
scripts/vm_run.sh            # boots headless: ssh on localhost:2222, sim link on 5555
scripts/qnx_deploy.sh        # build, copy to the VM, start PRUDENCE
```

On a hardened image, `qnx_deploy.sh` rebuilds the image with the new binaries
and reboots the VM. This takes about a minute and wipes `/data`, including the
black boxes. On a development image, it copies the binaries to
`/data/home/root/bin`. In both cases it copies the signed models to
`/data/prudence/models` and starts everything.

### 6. Start the simulator

On Windows, from the repository folder (WSL forwards `localhost:5555` to the VM):

```powershell
& "<path to>\Godot_v4.7.2-stable_win64_console.exe" --path sim -- --log=1
```

Or open `sim/project.godot` in the Godot editor and press Play. The link turns
**UP**, and the rover drives to a goal on its own. Click on the ground to set a
new goal. For the scripted demo with every scene in order, add
`--scenario=demo --seed=7`.

### 7. Check that it all works

```powershell
scripts\demo_check.ps1       # runs the demo and checks every scene: 13 of 13 PASS
```

### 8. Stop

```sh
ssh -p 2222 root@localhost sh /system/prudence/bin/prudence_start.sh stop
#   on a development image: sh /data/home/root/bin/prudence_start.sh stop
scripts/vm_stop.sh
```

### Optional: the rover model

The simulator draws its own simple rover. For the demo look, download NASA's
Curiosity model as glTF binary from
[NASA 3D Resources](https://science.nasa.gov/3d-resources/) and save it as
`models/nasa_curiosity/Curiosity_static.glb`. The simulator scales it to the
rover's physics size and splits it into moving wheels, rockers and bogies.
The model is used only for its looks. It is not part of this repository, and
NASA does not endorse this project.

---

## Using the simulator

### Screen

* **Top left, SIMULATOR:** the true state of the simulated rover: pose,
  speed, tilt, goal, battery and sun. QNX does not see this panel. It only
  gets the sensor data.
* **Below it:** the control-loop jitter graph, measured on QNX. It shows the
  last 60 s, with the 1 ms line and the peak marked.
* **Top right, QNX 8.0:** every value here is reported by the QNX processes:
  safety, navigation, mobility, AI planner, timing, energy plan and restarts.
  Its font shrinks on short windows so that it always fits.
* **Bottom left:** the event log. An event that repeats with new numbers
  stays on one line with a count (`x8`). The console (`--log=1`) prints every
  event.
* **Centre:** banners (e-stop, goal reached) and the latest verifier verdict.

State words are coloured: green for OK, UP, DRIVING and verified; amber for
fallback, attack, stale and holding; red for DOWN, E-STOP and REJECTED. The
word is always there too, so colour is never the only cue. For the same
reason, rejected paths are dashed as well as red.

Press **H** to switch between the one-line key hint and the full legend. The
legend shows a swatch of every colour on screen.

Press **Tab** to change how much the HUD shows:

* **full** (the default) shows every value, as described above;
* **clean** shows the scene, the banners and a one-line QNX status strip, for
  video;
* **compact** shows the key values only.

Press **V** for the next camera view and **Shift+V** for the previous one.
**C** jumps to the top view and back. The views glide into each other, and
none of them dips into the ground:

* **chase:** behind the rover, looking where it is going;
* **side:** beside it, to see the wheels, tilt and sinkage;
* **front:** ahead of it, looking back at it;
* **driver:** a nav camera just ahead of the body, showing the ground the
  rover is about to meet;
* **overhead:** steep, from above and behind, turning with the rover;
* **top:** straight down, north up, for the QNX map, the routes and the track
  (the wheel zooms);
* **cinematic:** a slow circle around it;
* **free:** right-drag to orbit, wheel to zoom. Right-dragging in any view
  switches to free from where the camera is.

In the far views (top, overhead, or zoomed out), the lines get wider and the
dust haze thins, so the routes stay readable.

The bottom hint line shows the current view.

### Reading it from your angle

| you want to know | look at |
|---|---|
| Is the rover safe right now? (10 seconds) | The centre banner and verdict, and the green, amber and red words under **SAFETY** and **NAVIGATION**. Or press Tab for the clean view, where one status line says it all. |
| Does the zero-trust claim hold? (judge) | Press 2 to 9 and watch each attack. The AI's path turns red and dashed, the amber fallback drives, **AI PLANNER** counts the rejections, and the log names the rule that caught each one. K, F and L show the fail-safes. The table in [Architecture](#zero-trust-rules-and-where-they-are-enforced) maps each rule to its QNX mechanism. |
| Is it real-time? (engineer) | The jitter graph and **TIMING** (p99 and max of the 100 Hz loop). For the full timeline, run `scripts/qnx_trace.sh`. |
| What did the rover see and decide? (scientist, operator) | Press G for the QNX map and P for the point cloud, then switch to the top view (C). **MOBILITY** compares what QNX estimated with the simulator's truth. On QNX, `roverwatch` streams the values and `bbdump` replays the 10 s before any e-stop. |
| What is it costing? (mission planner) | **ENERGY** on both panels: what the battery really did, and what QNX forecast and reserved for the route. |

| key | action |
|---|---|
| mouse click | new goal there |
| right-drag, wheel | orbit, zoom |
| 1 to 9 | what the untrusted AI does: 1 normal, 2 aim at rocks, 3 flood, 4 open the motor / fork / `setuid(0)`, 5 garbage messages, 6 stale timestamps, 7 replayed sequence numbers, 8 naive straight line, 9 CPU hog / priority escalation |
| K | kill the AI process (the supervisor restarts it) |
| F | freeze the depth sensor (e-stop) |
| L | drop the link for 3 s |
| R / T | new world / restart this run |
| C, P, G, J, H | top view, point cloud, QNX map, jitter graph, legend |
| Tab | HUD detail: full, clean, compact |
| V / Shift+V | next / previous camera view: chase, side, front, driver, overhead, top, cinematic, free |
| M | manual drive (W A S D). It bypasses QNX and is there for comparison only |

Keys 1 to 9 and K change only what the untrusted AI does. QNX accepts them
because `rover_io` runs with `-D` (demo mode), which `prudence_start.sh` sets.

### What the colours mean

* **Paths:** green is an AI path that passed verification. Red and dashed is
  an AI path that was rejected. Amber is the trusted A* fallback. White is the
  track the rover actually drove.
* **Routes compared:** thin yellow is feasible, dim red and dashed failed.
  Cyan is a recovery move. Red rings are keep-out zones.
* **QNX map cells:** red is an obstacle, orange too steep, amber risky soil,
  violet uncertain and faint green free.

### Options

Put these after `--` on the Godot command line:

| option | effect |
|---|---|
| `--seed=42` | world seed |
| `--scenario=NAME` | `flat rocky sand dunes narrow boulders crater mixed hidden lowconf slip percept multi impossible lowpower`, or `demo` (every demo scene on a timeline) |
| `--ai-mode=rocks` | start the AI in an attack mode |
| `--orbital=0` | no orbital terrain prior |
| `--sol-hour=17.5 --battery=0.3 --dust=0.5` | time of day, battery charge, dust |
| `--host=… --port=…` | where QNX listens (default `127.0.0.1:5555`) |
| `--top-view=1`, `--log=1` | top-down camera; print events to the console |
| `--hud=clean` | start with a given HUD detail: `full`, `compact` or `clean` |
| `--rover-model=primitive` | draw the built-in rover even if the NASA model is installed |
| `--cam-view=chase` | start with a camera view: `chase`, `side`, `front`, `driver`, `overhead`, `top`, `cinematic` or `free` |

The full list is at the top of `sim/scripts/main.gd`.

---

## On the QNX side

Log in with `ssh -p 2222 root@localhost`. On a hardened image the tools are in
`/system/prudence/bin`; on a development image they are in
`/data/home/root/bin`.

```sh
cat /dev/rover/status                       # live telemetry from every process
roverwatch nav model ai_cpu                 # subscribe: prints keys as they change
pidin -f anp | grep -E "ai_planner|verifier|motor_rm|supervisor"   # priorities
slog2info -b supervisor                     # structured logs (also: verifier, motor_rm, ...)
cat /tmp/ai_planner.log                     # "uid 1000, priority 10, abilities denied and locked"
```

**Signed model hot-swap.** `make -C qnx models` builds three models:

* `model2`, a signed update;
* `model3`, signed but faulty;
* `model4`, a copy of `model2` with one byte changed.

```sh
modelctl load /data/prudence/models/model4.pmdl   # refused: signature does not match
modelctl load /data/prudence/models/model2.pmdl   # loads, passes probation
modelctl load /data/prudence/models/model3.pmdl   # zigzags, rejected, rolled back on its own
modelctl status
modelctl rollback
```

**Black box.** The supervisor saves the last 10 s of control data on every
e-stop:

```sh
ls /data/prudence/blackbox
bbdump -s /data/prudence/blackbox/bb_0001.pbb     # summary: why, what the rover did
bbdump    /data/prudence/blackbox/bb_0001.pbb     # CSV, one row per 10 ms cycle
```

`bbdump` also builds for the host (`make -C qnx` puts it in `qnx/out/host/`),
so a copied-off file reads the same on a PC.

**Proof that the hardening holds**, on a hardened image:

```sh
on -T prudence_supervisor_t /data/home/root/bin/supervisor
#   on: Operation not permitted   (the kernel refuses code outside the signed partition)
touch /system/x
#   Read-only file system
```

**Kernel trace** (System Profiler). From WSL, with the sim connected:

```sh
scripts/qnx_trace.sh 2 demo   # media/trace/demo.kev (opens in Momentics), .txt, .png timeline
```

**Security policy workflow.** This is needed only if you change what a
process does:

1. Run a hardened image; `--secpol=open` learns any rules that are missing.
2. `scripts/vm_secpol_harvest.sh` copies the learned rules to `media/secpol/`.
3. Add the needed rules for the `prudence_*` types to
   `qnx/image/prudence.secpol`.
4. `python3 scripts/secpol_merge.py media/secpol/policy.txt` writes
   `qnx/image/policy.secpol`.
5. Rebuild the image with `scripts/vm_build.sh`.

Requests a restricted type was refused show up in `media/secpol/errors.txt`.

---

## Tests and measurements

| what | how |
|---|---|
| unit tests (host, with address and UB sanitizers) | `make -C qnx test` |
| every demo scene behaves as claimed | `scripts\demo_check.ps1` |
| kill or freeze each QNX process while driving | `scripts/kill_test.sh` |
| 50-run soak with attacks and CPU stress | `scripts\soak.ps1` |
| all terrain scenarios | `scripts\scenarios.ps1 -Seeds 1` |
| control-loop jitter under load (on QNX) | `qnx/target/jitter_bench.sh` |
| kernel timeline of one demo | `scripts/qnx_trace.sh` |
| AI offline evaluation | `make -C qnx aieval && qnx/out/host/aieval eval -n 3000 -s 99` |

The PowerShell scripts find Godot under WinGet's package folder. Pass
`-Godot <path>` or set `GODOT` if it is somewhere else. They all talk to the
real QNX VM, so start it first (steps 5 and 6).

## Troubleshooting

| symptom | cause and fix |
|---|---|
| The sim shows link **DOWN**, or link UP but nothing moves, after the VM was restarted | Windows can keep a stale WSL port forward. Run `wsl --shutdown` in PowerShell, then `scripts/vm_run.sh` and `scripts/qnx_deploy.sh` again. |
| `/dev/kvm` not found in WSL | Nested virtualization is off. See [step 1](#1-wsl2-with-kvm-windows-only), or enable virtualization in the BIOS. |
| `mkqnximage: Unknown option --prudence-prio` | Build through `scripts/vm_build.sh`. It installs PRUDENCE's image options into the VM directory. |
| `on: Operation not permitted (/data/home/root/bin/supervisor)` | This is a hardened image working as intended: only `/system` is trusted. Start with `sh /system/prudence/bin/prudence_start.sh`, or deploy with `scripts/qnx_deploy.sh`. |
| A hardened image has no `/system/prudence/bin` | The image was built before `make -C qnx all`. Build the binaries, then run `scripts/vm_build.sh` again. |
| `modelctl load` refuses every model | The models were signed with a different key than the one compiled into the supervisor. Redo step 3, then `make -C qnx all models` and `scripts/qnx_deploy.sh`. |
| `rt_probe: Resource busy` | A previous benchmark is still running: `slay -f rt_probe; slay -f cpuhog`. |
| The e-stop count goes up each time the sim is restarted | This is expected. When the link drops, the sensor data goes stale, and QNX stops the rover (`STATE STALE`). |
| The window is larger than the screen | The sim shrinks its window to fit the screen at start. Screenshot runs (`--screenshot=`) keep 1600 x 900. |

## Repository

| path | contents |
|---|---|
| `qnx/src/` | the QNX processes: `rover_io`, `perception`, `ai_planner`, `verifier`, `motor_rm`, `supervisor` |
| `qnx/lib/` | portable C shared by QNX and the host tests: map, A*, checker, terrain, energy, pursuit, network |
| `qnx/common/` | IPC structs, priorities, the simulator link protocol, the black-box format |
| `qnx/tools/` | `modelctl`, `bbdump`, `roverwatch`, `mkmodel`, `aigen` (AI data, oracle), `rt_probe`, `cpuhog` |
| `qnx/image/` | `mkqnximage` options (`opt_prudence_*`) and the security policy |
| `qnx/keys/` | the public key for AI model signatures |
| `qnx/tests/` | host unit tests |
| `qnx/target/` | scripts that run on QNX |
| `sim/` | Godot 4 simulator (GDScript) |
| `ai/` | training ([ai/README.md](ai/README.md)) |
| `scripts/` | VM, deploy, trace, policy and test scripts |
| `docs/` | [architecture](docs/architecture.md), [codelab](docs/codelab.md), [metrics](docs/metrics/README.md) |

## Limits

* It is a simulation. The physics (slip, sinkage, crust) is a simple model, not
  a terramechanics solver. The depth camera is idealized apart from noise.
* QNX runs in a virtual machine on a laptop. Rare control periods late by more
  than 5 ms were traced to the host pausing the whole VM (see the metrics).
* The verifier checks the paths it is given against the map it has. It cannot
  see hazards its sensors cannot see. The slip, sinkage and tilt monitors and
  the bumpers are the backstop for those.
* Some worlds have no safe way through. In the 8-seed soak, seed 8 never
  reaches its goal: the terrain blocks every direct path, and the rover keeps
  holding rather than risk one. That is the intended behaviour, but it is not
  a success.

## License

MIT. See [LICENSE](LICENSE).
