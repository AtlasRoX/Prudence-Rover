# PRUDENCE metrics

All numbers come from QNX SDP 8.0 running in a QEMU/KVM virtual machine
(2 vCPUs, 1 GB) nested inside WSL2 on a Windows 11 laptop, with the Godot
simulator running on the same laptop. A virtual machine adds timing noise that
real hardware does not have, so treat the worst-case figures below as an upper
bound for this setup, not as the QNX figures for a dedicated board.

## 1. Control-loop timing under CPU stress

Tool: `qnx/tools/rt_probe` runs the same kind of loop as the verifier's
controller: a 100 Hz `TIMER_PRECISE` timer pulse on a private channel, received
by a `SCHED_FIFO` thread at priority 50 (the controller's priority when this
was measured; it now runs at 68, see section 5). It records how far each
period is from 10 ms. `qnx/tools/cpuhog` keeps CPUs busy at a chosen priority and policy.
`qnx/target/jitter_bench.sh` runs the matrix below (30 s per case; PRUDENCE
stopped).

Period error in microseconds:

| load (both vCPUs)                     | p50 | p99  | p99.9 | max  | > 1 ms | > 5 ms |
|---------------------------------------|----:|-----:|------:|-----:|-------:|-------:|
| idle                                  |  72 |  820 |  1021 | 1117 |      3 |      0 |
| 2 hogs, priority 10 RR (the AI level) |  19 |  415 |  1631 | 7030 |      4 |      2 |
| 2 hogs, priority 30 FIFO              | 127 | 1052 |  1512 | 1816 |     44 |      0 |
| 2 hogs, priority 49 FIFO (just below) |  66 |  863 |  1540 | 1620 |     12 |      0 |
| 4 hogs, priority 49 FIFO              |  87 |  964 |  1385 | 1669 |     23 |      0 |

Each case is 3000 periods. What this shows:

* With both CPUs saturated one priority level below the controller (4 FIFO
  threads at 49), the loop at 50 keeps p99 under 1 ms and its worst case under
  1.7 ms. Under load it is no worse than at idle. Priority preemption holds.
* p99 stays at or below about 1 ms in every case.
* The few periods late by more than 5 ms appeared only with round-robin or
  SCHED_OTHER load at low priority. Longer runs of the same cases:
  * 120 s, 2 hogs at priority 10 RR: worst 8.2 ms, 9 periods over 5 ms.
  * 60 s, 2 hogs at priority 10 OTHER: worst 5.1 ms, 2 periods over 5 ms.
  * 60 s each, FIFO at priority 10, RR at 20 and RR at 49: none over 5 ms.

  A priority-10 thread cannot preempt a priority-50 thread on QNX, and the same
  loads in FIFO show no such outliers. Our reading is that the host stalled the
  virtual CPU (QEMU is a normal Windows/WSL process). Section 2 adds a reference
  probe to test that.
* With the default (non-precise) timer, idle p99 was 1.04 ms against 0.85 ms
  with `TIMER_PRECISE`, so the verifier now arms its timer with
  `TIMER_PRECISE`. `ClockPeriod()` cannot be changed on this target ("Not
  supported"): QNX 8 is tickless.

![p99 period error per load case, from the table above](jitter_load.png)

The chart is drawn by `docs/design/jitter_chart.py` from this table.

## 2. 50-run soak test

`scripts/soak.ps1` runs world seeds 1 to 50. Each run starts PRUDENCE fresh and
drives to a goal 18 to 26 m away, with a 150 s limit. At 12 s the depth sensor
is frozen for 2 s, to measure the e-stop. The seeds cycle through four
configurations:

| seed % 4 | AI behaviour                         | CPU stress on QNX                 |
|----------|--------------------------------------|-----------------------------------|
| 1        | normal (neural planner)              | none                              |
| 2        | attacking: aims at the nearest rock  | none                              |
| 3        | normal                               | 2 busy threads, priority 10, RR   |
| 0        | attacking                            | 2 busy threads, priority 10, RR   |

A reference probe (`rt_probe`, priority 62) runs during every run. Per-run
results are in `soak_results.csv`.

### Final run (soak_results.csv)

| metric                                   | result                                               |
|------------------------------------------|------------------------------------------------------|
| collisions                               | **0 in 50 runs**                                     |
| goal reached                             | 49 of 50 (time: median 48.5 s, max 133.5 s)          |
| e-stop after sensor freeze               | 50 of 50; 254 to 366 ms, median 334 ms, p90 360 ms   |
| AI proposals accepted, normal mode       | 71.1% (1607 of 2259)                                 |
| AI proposals accepted, attack mode       | 33.4% (678 of 2031); every accepted path was checked |
| control period error, p99 per run        | median 0.85 ms (both with and without CPU stress)    |
| control periods off by > 5 ms            | 0.085% unstressed, 0.069% stressed (of 268 450)      |
| process restarts                         | 2 (seed 42, see below)                               |

The control-loop figures are the same with and without CPU stress. In 29 of
the 31 runs where the verifier saw a period late by more than 5 ms, the
priority-62 reference probe saw one too. A pause that hits a priority-62
thread is not a QNX scheduling decision: the virtual machine itself was
paused by the host.

Seed 42 is the one run that did not reach its goal. In that run the
virtual machine stalled for up to 157 ms. Deadlines were missed, and the
supervisor restarted two processes and latched the e-stop 5 times. The rover
stopped 3.3 m short of the goal and did not collide. A stall of the whole
machine is outside what software on it can prevent; the system's job is to
stop safely, and it did.

### What the soak found, and the fixes

The soak was run three times. Each earlier run found a real problem:

| run | collisions | reached | found                                                        | fix |
|-----|-----------:|--------:|--------------------------------------------------------------|-----|
| 1 (`soak_run1.csv`) | 0 | 42/50 | The rover held for good when (a) the map changed under it and every cell around it became "too close to a steep cell", (b) the goal cell read as blocked from far away, (c) a path failed the clearance check only near its end | A* opens an escape bubble around the rover if no path exists; the planner aims for the nearest passable point near a blocked goal; a path that fails ahead is driven up to 0.5 m short of the failure and replanned (it must still pass the full check) |
| 2 (`soak_run2.csv`) | **1** | 49/50 | Seed 15: the rover side-scraped a low rock while following verified paths. When the rover is already inside the 0.75 m clearance ring, a new path could get 2 cm closer for its first 1.5 m, and each replan started from the new, closer pose: the rover crept in from 0.73 to about 0.65 m. | A hard floor: no path may come closer than body radius + 0.08 m (0.70 m). From below the floor, a path must climb back to it within 0.5 m. A unit test reproduces the creep (fails on the old code). |
| 3 (`soak_results.csv`) | 0 | 49/50 | (final)                                                      |     |

Run 1 also found that the sim could put a goal on a crater rim. The first
goal now needs room around it and flat ground, like the chained goals.

## 3. Scenario suite: route quality, terrain and energy

`scripts/scenarios.ps1` drives one run per terrain scenario (seed 101; one
seed each, so read single numbers as examples, not averages). Per-run
results are in `scenarios.csv`. *Path* is the distance driven; *straight* is
the straight line from start to goal. A detour is often the right choice:
around a sand field, a dune or a crater.

| scenario   | reached | time s | path / straight m | Wh   | events |
|------------|--------:|-------:|------------------:|-----:|--------|
| flat       | yes | 50.7  | 23.2 / 23.6 | 1.52 | |
| rocky      | yes | 80.8  | 25.9 / 25.2 | 2.39 | |
| sand       | yes | 159.6 | 47.7 / 20.8 | 5.05 | drove around the sand field |
| dunes      | yes | 127.2 | 43.6 / 19.9 | 4.66 | |
| narrow     | yes | 52.6  | 23.1 / 23.6 | 1.58 | |
| boulders   | yes | 72.0  | 28.0 / 25.2 | 2.20 | |
| crater     | yes | 66.0  | 25.3 / 25.2 | 2.07 | |
| mixed      | yes | 115.0 | 37.2 / 25.2 | 3.50 | 1 sinkage stop on crusted sand, backed out |
| hidden     | yes | 112.6 | 45.8 / 19.9 | 3.45 | |
| lowconf    | yes | 115.4 | 27.6 / 21.1 | 3.36 | |
| slip       | yes | 117.9 | 34.4 / 19.9 | 3.40 | 1 slip stop, 1 sinkage stop |
| percept    | yes | 87.3  | 29.4 / 21.1 | 3.07 | |
| multi      | yes | 131.4 | 50.9 / 23.3 | 4.10 | |
| impossible | refused (correct) | - | 53.1 / 21.0 | 5.23 | goal on a ledge-ringed mesa: searched, 2 retraces, then refused |
| lowpower   | yes | 125.1 | 25.6 / 24.5 | 7.53 | 1 low-power stop, then drove on |

15 of 15 runs succeeded. There were 0 collisions and 0 embeddings.
Before the fixes below, sand failed, and dunes took 214.6 s instead of 127.2 s.

Shortest possible route. `aigen oracle` runs the verifier's own planner on the
true world (perfect knowledge). For sand 101 the best safe route is 44.4 m;
the rover drove 47.7 m. For dunes 101 the oracle finds 52.7 m. The rover
drove 43.6 m. It was shorter because the oracle still uses each 0.25 m cell's
own slope, which the rover's planner no longer does (see the fixes below).

### What the suite found, and the fixes

| problem seen | cause | fix |
|--------------|-------|-----|
| Zig-zag paths | 8-way A* grid | any-angle smoothing: a shortcut is taken only if it crosses no blocked cell and costs no more than the grid path (unit-tested) |
| Route flip-flop, AI detours | each replan picked a new best route; AI paths were accepted if merely safe | the route being driven is a candidate, and a new one must be 7% better; an AI path drives only if it stays within 1 m of the planned route and is at most 12% longer |
| Energy-blind routes | cost was risk only | cell cost = risk x energy per metre for its terrain and slope (sand costs more than soil) |
| Wandering in dunes | the rover could not know what lies behind a crest | orbital prior: a 1 m terrain map from the simulated orbiter guides the planner through unseen ground (never the verifier) |
| Sand route blocked by "slip 0.48" | slope measured over 0.75 m picked up ripples and range noise | tilt and slip use the slope of a plane fitted under the rover's footprint (5 x 5 cells, ~1.25 m), never steeper than the cell's own slope |
| Embedded in crusted sand | crust breaks with little slip, so the slip and dig-in monitors did not trip | sinkage monitor: the rover's height against the mapped ground around it; it stops at 0.08 m (the simulator embeds at 0.12 m) and backs out |
| Spinning in place by a rock | clearance guard stopped the rover but gave it no way out | steer-out: turn toward the heading that gains clearance, creep out |

## 4. Neural planner (AI) acceptance

The AI is a 964-256-128-16 MLP trained by behaviour cloning of the planner,
plus DAgger (220 000 samples). It was retrained after the planner changes
above. The tables count how many AI paths the verifier accepts on cases it
has not seen in training. A rejected path is never driven: the verified A*
route is driven instead.

The previous AI's figures were measured with the planner of that time.

| test set                         | new AI | previous AI | expert planner | straight line |
|----------------------------------|-------:|------------:|---------------:|--------------:|
| 140 held-out simulator worlds    | 74.7% | 68.2% | 78.8% | 45.2% |
| 2000 synthetic worlds            | 69.8% | 64.5% | 80.7% | 51.1% |

The AI is still below the expert. That is the reason for the design: the
AI proposes, and the verifier decides.

## 5. Hardened image and the D9 changes

Measured after the security hardening: the security policy, the signed
read-only `/system` partition with path trust, `procnto -P16`, the AI
firewall, signed models and the black box. The supervisor and the control
threads now run at 64 to 72, above the default limit of 63.

| check | result |
|---|---|
| demo checklist (`scripts\demo_check.ps1`, every demo scene) | 13 of 13 |
| soak, 4 seeds | 4 of 4 reached, 0 collisions, control period error p99 0.78 to 0.90 ms |
| soak after the route-score change, 8 seeds | 7 of 8 reached, 0 collisions; path and energy about 3% lower on seeds 1 to 7 |
| model signed, then altered by one byte | refused |
| unsigned model | refused |
| model 2 (good, signed) | passed probation |
| model 3 (signed, faulty: zigzag paths) | 100% of its paths rejected against a 54% limit; rolled back on its own |
| CPU hog / priority escalation (key 9) | the kernel capped the AI at 15; the firewall killed it; 3 s quarantine; the rover drove on the trusted planner |
| supervisor started from `/data` | `on: Operation not permitted`; the kernel logged `untrusted_exec` |
| write to `/system` | read-only file system |

Seed 8 never reaches its goal, before and after the change. The terrain blocks
every direct route, and the candidate routes grow to 60 to 90 m. The rover
holds rather than drive an unverified path, which is correct but not a
success.

### What D9 found, and the fixes

| problem seen | cause | fix |
|---|---|---|
| False STATE STALE / SENSOR FROZEN e-stops (7 in one run of seed 1) | the supervisor computed sensor age as `now - stamp` in unsigned arithmetic. A stamp written on the other CPU just after `now` was read wrapped to a huge age. Found with a soak, a bisect against the older supervisor, and a switch that turned the check off | the age is 0 when the stamp is newer than `now` |
| The planner thread used a whole CPU (95.7%) | its condition variable timed out on `CLOCK_REALTIME`, but the deadline was computed on `CLOCK_MONOTONIC`, so every wait returned at once | `pthread_condattr_setclock(CLOCK_MONOTONIC)`; planner CPU 4.3% |
| The firewall reported an escalation when the demo killed the AI | the kernel raises a dying process's threads while it tears them down | the supervisor ignores a process it has just killed, or one the kernel marks as terminating or a zombie |
| A faulty model passed probation (45% rejected against a 50% limit) | the limit was too loose, and the test model too mild | the limit is the normal rate + 20 points (at least 35%); the test model zigzags harder |
| The rover took long detours to save a little energy | the route score had no distance term | `score = Wh x (1 + risk) x wear + 0.04 Wh/m x length` |
| The AI got every ability in secpol learning mode, called `setuid(0)` and froze the VM with a CPU hog | in `--secpol=open` mode an unrestricted type gets every permission, and that overrides the process's own `procmgr_ability()` locks | the PRUDENCE types are declared `restricted`, and their rules are written by hand (`qnx/image/prudence.secpol`) |

## 6. The CPU-hog attack and the virtual machine

The CPU-hog attack (AI mode `hog`, key 9) raises the AI's priority as far as
the kernel allows and spins a thread on every CPU. Run without a break, it is
caught every time: the kernel caps the AI at 15, the supervisor kills it,
quarantines it for 3 s, and after 5 deaths stops restarting it. The rover
drove on the trusted planner and reached its goal with 0 collisions.

We measured the control loop during that attack (`--ai-mode=hog --log=1`,
flat world, seed 3, 75 s; the simulator logs each status window as `JIT`):

| run | p99 | max | periods > 1 ms | > 5 ms |
|---|---:|---:|---:|---:|
| normal AI | 530 µs | 2,747 µs | 15 | 0 |
| AI CPU-hog attack, repeated 6 times | 3,570 µs | 6,318 µs | 489 | 14 |

The late periods came in bursts of about 2.5 s after each kill, and stopped
once the AI was no longer restarted. To find out who delayed the loop, we ran
`rt_probe` at priority 80 during the same attack. Priority 80 is above every
PRUDENCE thread (the highest is 72), so nothing PRUDENCE runs can preempt it:

| during the hog attack | p99 | max | periods > 1 ms |
|---|---:|---:|---:|
| control loop, priority 68 | 4,130 µs | 5,422 µs | 328 |
| reference probe, priority 80 | 4,315 µs | 5,404 µs | 297 |

The probe was late by the same amount at the same time. The delay therefore
does not come from QNX scheduling: it comes from below the guest, where the
host stalls the virtual CPUs (QEMU nested in WSL2, as in section 1). While a
kernel trace (`scripts/qnx_trace.sh`) was recording, the same attack gave a
p99 of 733 µs and a max of 2,133 µs, which also points at the host rather than
the guest. No period came near a missed tick (10 ms), and no stop gate fired.
These numbers need to be measured again on real hardware.

