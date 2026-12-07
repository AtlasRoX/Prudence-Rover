# Codelab: put an untrusted AI behind a QNX safety gate

**Time:** about 45 minutes. **Level:** you know C and have used a Unix shell;
no QNX experience needed.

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

The code is in [`docs/codelab/src`](codelab/src). Every output shown below was
recorded on QNX 8.0 x86_64 in QEMU.

---

## 1. Set up

You need:

* QNX SDP 8.0 (a free non-commercial license from
  [QNX Everywhere](https://www.qnx.com/products/everywhere/)), installed on
  Linux or in WSL2 at `~/qnx800`;
* a QNX x86_64 target you can reach over ssh as root. The repository's
  scripts build and boot one under QEMU:

```sh
git clone https://github.com/AtlasRoX/Prudence-Rover.git
cd Prudence-Rover
sudo apt install build-essential qemu-system-x86 openssh-client
scripts/vm_build.sh      # QNX image with mkqnximage, about a minute
scripts/vm_run.sh        # boots it headless; ssh on localhost:2222
```

Build the codelab programs with the QNX compiler, `qcc`, and copy them over:

```sh
source ~/qnx800/qnxsdp-env.sh
make -C docs/codelab/src
PRUDENCE_DEPLOY_DIR=/data/home/root/codelab scripts/vm_deploy.sh \
    docs/codelab/src/motor_gate docs/codelab/src/driver docs/codelab/src/rogue
ssh -p 2222 root@localhost
cd /data/home/root/codelab
```

The rest runs in that QNX shell.

## 2. A gate in the namespace: the resource manager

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
c-w--w--w-  1 root root 0,   1 2026-12-07 07:29 /dev/codelab/motor
```

## 3. A controller nothing can delay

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
driver: 200 periods, worst period error 727 us
driver: now hanging (device still open); the gate must stop the wheels
```

On a virtual machine the worst period error is well under a millisecond. After
two seconds `driver` simulates a hang: it stops writing but keeps the device
open. Look at what the gate did:

```
motor_gate: open by pid 92467223 (root)
motor_gate: commands flowing, v = 0.50 m/s
motor_gate: E-STOP, no command for 50 ms
```

## 4. The dead-man timer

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

## 5. Lock down the untrusted process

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
motor_gate: DENIED open by pid 92475415 uid 1000
```

Three different mechanisms refused it: the gate's credential check, the uid
change it locked itself, and the fork ability it denied.

Clean up with `slay motor_gate`.

## 6. How the rover uses this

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

## 7. Try next

* Allow only one writer: count opens for writing in `gate_open()` and refuse a
  second one with `EBUSY`, as `motor_rm` does. Then run two `driver`s.
* Change `DEADMAN_MS` to 20 and run `driver` under load
  (`qnx/tools/cpuhog` in the repository) to see the effect of priorities.
* Read `qnx/src/supervisor/supervisor.c`: it starts every process with
  `posix_spawn()`, turns `waitpid()` results into pulses, and restarts a crashed
  process in about 100 ms.
* Let the kernel enforce the gate as well. In this codelab, `motor_gate`
  refuses `rogue` itself, in `gate_open()`. With a QNX security policy
  (`secpol`), the kernel refuses `rogue`'s connection before `motor_gate`
  even sees it. PRUDENCE does this on its hardened image: see section 8 of
  the [architecture](architecture.md#8-hardening-what-the-kernel-enforces)
  and the policy in `qnx/image/prudence.secpol`.
