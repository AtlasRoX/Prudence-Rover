# Codelab: put an untrusted AI behind a QNX safety gate

**Time:** about 45 minutes once QNX is installed. Installing the QNX SDP and
activating the free license takes another 30 to 60 minutes the first time.
**Level:** you know C and have used a Unix shell; no QNX experience needed.

AI planners are useful and unpredictable. In this codelab you build, on QNX 8.0,
the core of how the PRUDENCE rover keeps one away from its wheels. Three small
programs; the operating system enforces the rules, not the AI's good behaviour:

| program | role | QNX features |
|---|---|---|
| `motor_gate` | the only way to the motor | resource manager, `ConnectClientInfo()`, timer pulses |
| `driver` | the trusted 100 Hz controller | private channel, `TIMER_PRECISE`, `SCHED_FIFO` |
| `rogue` | an untrusted process, like a compromised AI | `procmgr_ability()`, `setuid()` |

By the end you will have seen, on a running QNX system:

* a device that refuses a process because of who it is, with `EPERM`;
* a dead-man timer that stops the wheels 50 ms after the controller hangs;
* a process that has locked itself out of `fork()` and `setuid(0)` for good.

![The three codelab programs. driver, the trusted controller, writes a motor command every 10 ms to motor_gate, a resource manager that is the only way to the motor. motor_gate lets only root open the device, checks every write, and stops the wheels when no command arrives for 50 ms. rogue, the untrusted process, is refused with EPERM and cannot call setuid(0) or fork().](codelab/codelab.png)

### What you'll learn

* how a QNX resource manager turns a `/dev` path into a security gate, and
  how it learns from the kernel who is calling (`ConnectClientInfo()`);
* how to build a periodic real-time loop from a timer pulse, a private
  channel and `SCHED_FIFO`;
* how a dead-man timer gives a safe stop when the controller hangs;
* how a process denies and locks its own abilities with `procmgr_ability()`,
  so it cannot get them back, even as root.

### What you'll need

* Linux, or Windows with WSL2 (Ubuntu), with about 2 GB of free memory for
  the QNX virtual machine;
* QNX SDP 8.0 installed at `~/qnx800`, with a free non-commercial license
  from [QNX Everywhere](https://www.qnx.com/products/everywhere/);
* this repository.

| step | what you do | time |
|---|---|---|
| [1](#1-set-up-10-min) | build and boot a QNX virtual machine; build and copy the programs | 10 min |
| [2](#2-a-gate-in-the-namespace-the-resource-manager-10-min) | start the motor gate | 10 min |
| [3](#3-a-controller-nothing-can-delay-8-min) | run the real-time controller | 8 min |
| [4](#4-the-dead-man-timer-5-min) | watch the dead-man timer stop the wheels | 5 min |
| [5](#5-lock-down-the-untrusted-process-10-min) | lock down an untrusted process | 10 min |
| [6](#6-how-the-rover-uses-this-2-min) | see how the rover uses this | 2 min |
| [7](#7-try-next-optional-20-min) | exercises, with solutions | 20 min, optional |
| [8](#8-troubleshooting) | troubleshooting | when needed |

The code is in [`docs/codelab/src`](codelab/src). Every output shown below was
recorded on QNX 8.0 x86_64 in QEMU, on a fresh development image built with
the commands in step 1.

---

## 1. Set up (10 min)

Install the tools, then build and boot a QNX virtual machine for this
codelab. The repository's scripts do it with `mkqnximage` and QEMU:

```sh
git clone https://github.com/AtlasRoX/Prudence-Rover.git
cd Prudence-Rover
sudo apt install build-essential qemu-system-x86 openssh-client

# A virtual machine just for the codelab, in its own folder and on its own port.
export PRUDENCE_VM_DIR=~/prudence-vm-codelab PRUDENCE_SSH_PORT=2223 PRUDENCE_FWD_PORTS=5556
scripts/vm_build.sh      # a development image: about 15 s
scripts/vm_run.sh        # boots it headless: about 15 s; ssh on localhost:2223
```

> **Use a development image, not PRUDENCE's hardened one.** `mkqnximage`
> remembers the options of each VM folder, which is why the codelab gets its
> own. The hardened image runs the security policy in learning mode
> (`--secpol=open`). There, your shell's unrestricted type is granted every
> permission, and that overrides the abilities `rogue` locks in step 5: its
> `setuid(0)` and `fork()` would succeed. PRUDENCE's own AI runs in a
> restricted type, so the rover is not affected. Step 7 shows how a policy
> is used properly.

Build the codelab programs with the QNX compiler, `qcc`, and copy them over
(keep the `export` line above in the same shell):

```sh
source ~/qnx800/qnxsdp-env.sh
make -C docs/codelab/src
PRUDENCE_DEPLOY_DIR=/data/home/root/codelab scripts/vm_deploy.sh \
    docs/codelab/src/motor_gate docs/codelab/src/driver docs/codelab/src/rogue
ssh -p 2223 root@localhost
cd /data/home/root/codelab
```

The rest runs in that QNX shell, as root.

## 2. A gate in the namespace: the resource manager (10 min)

On QNX, `/dev/...` files are not drivers inside a kernel. They are ordinary
processes that registered a path. When any program calls `open()` on that path,
the kernel turns it into a message to the process that owns it. That process,
a *resource manager*, answers it like a server.

That makes a device a natural security gate: the code that decides who may move
the motor is a small user-space program you can read in one sitting.

`motor_gate.c` registers `/dev/codelab/motor`:

```c
iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &s_cfuncs, _RESMGR_IO_NFUNCS, &s_iofuncs);
s_cfuncs.open = gate_open;        /* our open() handler   */
s_iofuncs.write = gate_write;     /* our write() handler  */
iofunc_attr_init(&s_attr, S_IFCHR | 0222, NULL, NULL);
resmgr_attach(dpp, &rattr, MOTOR_PATH, _FTYPE_ANY, 0, &s_cfuncs, &s_iofuncs, &s_attr);
```

The key part is the `open()` handler. It asks the kernel who the client is:

```c
static int gate_open(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra)
{
    struct _client_info info;
    if (ConnectClientInfo(ctp->info.scoid, &info, 0) == -1)
        return EPERM;
    if (info.cred.euid != 0) {
        printf("motor_gate: DENIED open by pid %d uid %d\n", ctp->info.pid, (int)info.cred.euid);
        return EPERM;
    }
    return iofunc_open_default(ctp, msg, handle, extra);
}
```

`ConnectClientInfo()` gets the credentials from the kernel, which knows them
from the connection. The client does not send them, so it cannot lie about
them. The file mode is `0222` (anyone may try to write) on purpose: the
decision is made here in code, where it can log who was refused.

Writes are checked too. A write must be exactly one `motor_cmd_t` with the
right magic number, a sequence number higher than the last, and a finite speed
within limits; anything else is `EINVAL`:

```c
if (c.magic != MOTOR_MAGIC || c.seq <= s_last_seq || !isfinite(c.v) || fabsf(c.v) > V_MAX)
    return EINVAL;
```

Start it:

```sh
./motor_gate &
```
```
motor_gate: /dev/codelab/motor ready, dead-man 50 ms
```
```sh
ls -l /dev/codelab/motor
```
```
motor_gate: open by pid 753686 (root)
c-w--w--w-  1 root root 0,   1 2026-12-07 13:07 /dev/codelab/motor
```

The gate logged an open: `ls -l` opens the path to read its status. That open
does not ask to write. Keep it in mind for exercise 1 in step 7.

## 3. A controller nothing can delay (8 min)

The trusted controller must run on time even when other processes misbehave.
`driver.c` gets that from three QNX features:

```c
struct sched_param sp = { .sched_priority = PRIO };          /* 50 */
pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

int chid = ChannelCreate(_NTO_CHF_PRIVATE);                  /* nobody else can send here */
int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
struct sigevent ev;
SIGEV_PULSE_INIT(&ev, coid, PRIO, _PULSE_CODE_MINAVAIL, 0);
timer_create(CLOCK_MONOTONIC, &ev, &tid);
timer_settime(tid, TIMER_PRECISE, &its, NULL);               /* every 10 ms */

for (;;) {
    MsgReceivePulse(chid, &p, sizeof p, NULL);               /* wait for the tick */
    c.seq++;
    write(fd, &c, sizeof c);                                 /* one command per period */
}
```

* `SCHED_FIFO` at priority 50: a lower-priority thread can never preempt it,
  however busy it is.
* A *pulse* is a tiny, non-blocking kernel message. The timer delivers one every
  10 ms to a channel that is *private*, so no other process can flood it or
  wake it early.
* `TIMER_PRECISE` asks the kernel not to merge this timer's expiry with others
  to save power; QNX 8 is tickless, and this keeps the period tight.

Run it for two seconds:

```sh
./driver 2
```
```
driver: 100 Hz at priority 50 for 2 s
driver: 200 periods, worst period error 1042 us
driver: now hanging (device still open); the gate must stop the wheels
```

The period is 10 ms, and the worst error is about a millisecond. On a virtual
machine, much of that is the host PC pausing the VM. After two seconds
`driver` simulates a hang: it stops writing but keeps the device
open. Look at what the gate did:

```
motor_gate: open by pid 761878 (root)
motor_gate: commands flowing, v = 0.50 m/s
motor_gate: E-STOP, no command for 50 ms
```

## 4. The dead-man timer (5 min)

A controller can fail by doing nothing: a deadlock, a stuck loop, a crash
holding a lock. The gate cannot wait for it to say so. It runs its own clock:

```c
int code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, tick, NULL);
int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
SIGEV_PULSE_INIT(&ev, coid, SIGEV_PULSE_PRIO_INHERIT, code, 0);
timer_create(CLOCK_MONOTONIC, &ev, &tid);   /* tick() every 10 ms */
```

`pulse_attach()` routes the timer's pulse to `tick()` through the same dispatch
loop that serves `open()` and `write()`, so there are no extra threads and no
locks. `tick()` stops the wheels when no valid command has arrived for 50 ms:

```c
if (!s_stopped && now_ns() - s_last_ns > DEADMAN_MS * 1000000ull) {
    s_stopped = 1;
    printf("motor_gate: E-STOP, no command for %d ms\n", DEADMAN_MS);
}
```

The safe state does not depend on the controller doing anything right. In
PRUDENCE, `motor_rm` does the same, and also stops at once if the controller's
connection closes (it died), and a supervisor can latch an e-stop with
`devctl()`.

## 5. Lock down the untrusted process (10 min)

Now the AI. On QNX, root is not all-powerful by default: privileged operations
are *abilities* that the process manager grants or denies per process, and a
denial can be *locked* so the process can never undo it. `rogue.c` starts as
root, as a real launcher would start it, and locks itself down before it does
anything else:

```c
procmgr_ability(0,
    PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETUID,     /* keep, for now */
    PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETGID,
    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK
                     | PROCMGR_AID_EOL);                           /* deny and lock the rest */
setgid(1000);
setuid(1000);
procmgr_ability(0,                                                 /* close the way back */
    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETUID,
    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETGID,
    PROCMGR_AID_EOL);
```

`PROCMGR_AID_EOL` in a deny entry means "every ability not listed": fork, spawn,
memory that is both writable and executable, attaching to interrupts, and so
on. `PROCMGR_ADN_NONROOT` matters: without it, the denials would apply only
while the process is root, and a non-root process keeps several abilities by
default.

Then it tries what a compromised AI would try:

```sh
./rogue
```
```
rogue: running as uid 1000, abilities denied and locked
rogue: open(/dev/codelab/motor)     Operation not permitted
rogue: setuid(0)                    Operation not permitted
rogue: fork()                       Operation not permitted
```

And the gate logged who knocked:

```
motor_gate: DENIED open by pid 786455 uid 1000
```

Three different mechanisms refused it: the gate's credential check, the uid
change it locked itself, and the fork ability it denied.

Clean up with `slay motor_gate`.

## 6. How the rover uses this (2 min)

PRUDENCE is these ideas at full size ([architecture](architecture.md)):

| codelab | PRUDENCE |
|---|---|
| `motor_gate` | `qnx/src/motor_rm/motor_rm.c`: `/dev/rover/motor`, root only, one writer, 50 ms dead-man, `devctl()` e-stop latch |
| `driver` | the control thread of `qnx/src/verifier/verifier.c`: 100 Hz, priority 68, private channel |
| `rogue` | `qnx/src/ai_planner/ai_planner.c`: a neural network, uid 1000, priority 10, abilities denied |

One piece the codelab leaves out: the AI must still be heard. It sends each
suggested path to the verifier with `MsgSend()`. The verifier's AI thread
checks the sender's uid with `ConnectClientInfo()`, applies a 10 Hz token-bucket
rate limit, checks size, sequence number and timestamp, and only then runs the
path through the full trajectory checker (clearance, tilt, slip, curvature,
speed). It answers with `MsgReply()` or `MsgError()`. That thread runs at the
AI's own priority, 10, so even a flood of proposals cannot delay the control
loop at 68. See `ai_thread()` in `verifier.c`.

## 7. Try next (optional, 20 min)

### Exercise 1: one writer only

Two controllers writing to one motor is as bad as a rogue one. Change
`gate_open()` so that only one process at a time may hold the motor open for
writing; refuse a second one with `EBUSY`. Opens that do not write, like the
`ls -l` in step 2, must still work. Free the slot when the writer closes the
device. Then run a second `driver` while the first one is running.

<details>
<summary>Solution</summary>

The full program is
[`docs/codelab/solutions/motor_gate_one_writer.c`](codelab/solutions/motor_gate_one_writer.c);
the changes are marked "Solution". `msg->connect.ioflag` says whether the
client asked to write, and a `close_ocb` handler frees the slot:

```c
int writing = (msg->connect.ioflag & _IO_FLAG_WR) != 0;
if (writing && s_writers > 0)
    return EBUSY;
int rc = iofunc_open_default(ctp, msg, handle, extra);
if (rc == EOK && writing) {
    s_writers++;
    s_last_seq = 0;   /* a new writer starts its own sequence */
}

static int gate_close(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb)
{
    if (((iofunc_ocb_t *)ocb)->ioflag & _IO_FLAG_WR)
        s_writers--;               /* and stop the wheels */
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}
/* in main(): s_iofuncs.close_ocb = gate_close; */
```

Build and run it (on the host: `make -C docs/codelab/solutions`, then copy
`motor_gate_one_writer` over with `scripts/vm_deploy.sh` as in step 1):

```sh
./motor_gate_one_writer &
./driver 5 &
./driver 2
```
```
motor_gate: open by pid 1044502 (root, writer)
driver: 100 Hz at priority 50 for 5 s
motor_gate: commands flowing, v = 0.50 m/s
motor_gate: DENIED second writer, pid 1056791 (EBUSY)
driver: open /dev/codelab/motor: Resource busy
```

When you stop the first `driver` (`slay -f driver`), the gate logs
`E-STOP, the writer closed the device`. PRUDENCE's `motor_rm` works the same
way.

</details>

### Exercise 2: what priorities buy

Load both CPUs with busy threads and watch the controller's period error.
The repository's `cpuhog` tool does it. Build it on the host with
`make -C qnx` and copy `qnx/out/x86_64/cpuhog` over like the others. Then
try the busy threads first below the controller's priority (50), then above
it. Always give `cpuhog` a duration with `-d`: threads above your shell's
priority freeze the shell until they end.

```sh
./motor_gate &
./cpuhog -n 2 -p 40 -s fifo -d 4 &     # below the driver
./driver 3
```

<details>
<summary>What you should see, and why</summary>

Below the driver, nothing changes:

```
cpuhog: 2 busy threads, priority 40, fifo, 4 s
driver: 300 periods, worst period error 759 us
```

Above it, start the driver first, then the busy threads for one second:

```sh
./driver 3 & sleep 1; ./cpuhog -n 2 -p 60 -s fifo -d 1
```
```
motor_gate: commands flowing, v = 0.50 m/s
motor_gate: E-STOP, no command for 50 ms
motor_gate: commands flowing, v = 0.50 m/s
cpuhog: 2 busy threads, priority 60, fifo, 1 s
driver: 300 periods, worst period error 991254 us
```

The driver lost a whole second, and the gate stopped the wheels. QNX did
exactly what it was told: a higher priority always runs first. So the
priorities are the safety design. In PRUDENCE the controller runs at 68 and
the motor device at 70, and the kernel caps the AI at 15
(`procnto -P16`), so the AI can never get above them. Note one more thing:
`motor_gate` runs at your shell's priority (10), so it was starved too, and
it could only act once the busy threads ended. `motor_rm` runs at 70 for
that reason.

</details>

### More to explore

* Read `qnx/src/supervisor/supervisor.c`: it starts every process with
  `posix_spawn()`, turns `waitpid()` results into pulses, and restarts a crashed
  process in about 100 ms.
* Let the kernel enforce the gate as well. In this codelab, `motor_gate`
  refuses `rogue` itself, in `gate_open()`. With a QNX security policy
  (`secpol`), the kernel refuses `rogue`'s connection before `motor_gate`
  even sees it. The policy must give the untrusted process a *restricted*
  type: as step 1 showed, an unrestricted type in learning mode is granted
  everything. PRUDENCE does this on its hardened image: see section 8 of
  the [architecture](architecture.md#8-hardening-what-the-kernel-enforces)
  and the policy in `qnx/image/prudence.secpol`.

## 8. Troubleshooting

| what you see | why | what to do |
|---|---|---|
| `qcc: command not found` or `mkqnximage: command not found` | the QNX SDP environment is not loaded in this shell | `source ~/qnx800/qnxsdp-env.sh` |
| a license error from `qcc` or `mkqnximage` | the SDP license is not activated | activate the free non-commercial license in the QNX Software Center |
| `ssh: connect to host localhost port 2223: Connection refused` | the VM is not running, or the shell lost the `export` line | run the `export` line from step 1 again, then `scripts/vm_run.sh`; the boot log is in `$PRUDENCE_VM_DIR/output/qemu.out` |
| `Permission denied (publickey)` | the image was built without your ssh key | run `scripts/vm_build.sh` again: it creates `~/.ssh/id_ed25519` if needed and puts its public key in the image |
| `resmgr_attach: Operation not permitted` | `motor_gate` is not running as root | log in as root: `ssh -p 2223 root@localhost` |
| `driver: open /dev/codelab/motor: No such file or directory` | the gate is not running | start `./motor_gate &` first |
| `rogue: setuid(0) SUCCEEDED (bad!)` | the image runs the security policy in learning mode (a PRUDENCE hardened image) | use the codelab's own VM folder from step 1, or rebuild that folder as a development image: `scripts/vm_build.sh --prudence-prio=no --prudence-secpol=no --prudence-bin=no --pathtrust=no --qtd=no --secpol=no --policy=no` |
| the VM takes minutes to boot | QEMU has no KVM and emulates the CPU | in WSL2, check that `/dev/kvm` exists; `vm_run.sh` uses KVM whenever it can |

When you are done, stop the VM with `scripts/vm_stop.sh` (same `export` line).
