/*
 * supervisor: starts, watches and restarts the PRUDENCE processes (trusted,
 * highest priority).
 *
 *   - Spawns every process with posix_spawn(); stdout/stderr go to
 *     /tmp/<name>.log.
 *   - Death: a waiter thread turns waitpid() results into pulses, so a crash
 *     is seen at once and the process is restarted (at most 5 times a
 *     minute, then it stays down and the e-stop stays latched).
 *   - Hangs: every process sends heartbeat pulses. A process that misses its
 *     deadline is killed, which then counts as a death.
 *   - Sensor freeze (Z6): if the sim link is up but state or scans are older
 *     than STALE_MS, latch an e-stop in motor_rm with devctl(); release it
 *     after everything has been healthy for a second.
 *   - Priority firewall and CPU budget for the untrusted AI: every 20 ms it
 *     reads the priority of each AI thread from /proc (DCMD_PROC_TIDSTATUS);
 *     a thread above PRIO_AI is an escalation and the AI is killed at once.
 *     It also meters the AI's CPU time (clock_getcpuclockid) and kills it
 *     if it uses more than AI_CPU_BUDGET_PCT of a CPU for AI_CPU_WINDOW_MS.
 *     QNX 8 has no adaptive partitioning; this, the priority ceiling and
 *     the trusted threads above it do that job.
 *   - Black box: owns /prudence_blackbox, the verifier's flight recorder,
 *     and saves it to BB_DIR on every e-stop, crash or kill.
 *   - AI models: loads signed model files on request (modelctl), checks the
 *     ECDSA signature with qcrypto, publishes the weights read-only to the
 *     AI, and rolls a model back if the verifier rejects too many of its
 *     paths while it is on probation.
 *
 * Usage: supervisor [-d bin_dir] [-D] [-- ai_planner args...]
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/procfs.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <qcrypto/qcrypto.h>
#include <qcrypto/qcrypto_keys.h>

#include "mlp.h"
#include "model_pubkey.h"   /* MODEL_PUBKEY_PEM, generated from keys/model_sign_pub.pem */
#include "plog.h"
#include <secpol/secpol.h>
#include "prudence_ipc.h"

#define TICK_NS        10000000L  /* 10 ms */
#define STALE_MS       300
#define HEALTHY_MS     1000
#define GRACE_MS       3000       /* after a start, before heartbeats are due */
#define RESTART_DELAY_MS 100
#define AI_QUARANTINE_MS 3000     /* restart delay after the firewall kills the AI */
#define MAX_RESTARTS   5          /* per RESTART_WINDOW */
#define RESTART_WINDOW_MS 60000

#define AI_CPU_BUDGET_PCT 80      /* of one CPU ...                        */
#define AI_CPU_WINDOW_MS  2000    /* ... averaged over this long           */

#define BB_AFTER_MS    1000       /* save the black box this long after the event */
#define BB_GAP_MS      3000       /* events closer than this share one save */

#define PROBATION_N    20         /* AI path verdicts a new model is judged on */
#define VERDICT_RING   40

extern char **environ;

typedef struct {
    const char *name;
    int         hb_ms;      /* heartbeat deadline */
    int         critical;   /* failure latches the e-stop */
    pid_t       pid;
    uint64_t    started, last_hb, restart_at;
    int         restarts, window_restarts, gave_up;
    uint64_t    window_start;
} proc_t;

/* Index = enum proc_id. Start order is array order. */
static proc_t P[PROC_COUNT] = {
    [PROC_ROVER_IO]   = { "rover_io",   500,  1 },
    [PROC_PERCEPTION] = { "perception", 1000, 1 },
    [PROC_MOTOR_RM]   = { "motor_rm",   300,  1 },
    [PROC_VERIFIER]   = { "verifier",   300,  1 },
    [PROC_AI]         = { "ai_planner", 1500, 0 },
};

static const char *g_bin = "/data/home/root/bin";
static char **g_ai_args;
static int g_demo;          /* -D: rover_io accepts demo controls from the sim */
static int g_ai_argc;
static const sensor_shm_t *g_sens;
static int g_motor_fd = -1, g_rio_coid = -1;
static int g_latched;
static uint64_t g_healthy_since;
static uint32_t g_estops;
static char g_estop_reason[96] = "-";
static uint64_t g_recover_until;     /* hold the e-stop while a process restarts */
static char g_recover_why[48];
/* Supervisor state, shared by the check thread and the message thread.
 * Priority inheritance: the check thread (72) waiting for it lifts a
 * message thread that holds it at a low client's priority. */
static pthread_mutex_t g_sup;
static pthread_mutex_t g_rio_lock = PTHREAD_MUTEX_INITIALIZER;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void to_sim(uint16_t type, const void *payload, uint32_t len)
{
    pthread_mutex_lock(&g_rio_lock);
    if (g_rio_coid < 0)
        g_rio_coid = name_open(ROVER_IO_NAME, 0);
    if (g_rio_coid >= 0) {
        rio_to_sim_t h = { RIO_MSG_TO_SIM, type, len };
        iov_t iov[2];
        SETIOV(&iov[0], &h, sizeof h);
        SETIOV(&iov[1], (void *)payload, len);
        /* Never wait long: the checks must not stall behind the link. */
        uint64_t to = 20000000ull;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &to, NULL);
        if (MsgSendv(g_rio_coid, iov, 2, NULL, 0) == -1 && errno != ENOTCONN && errno != ETIMEDOUT) {
            name_close(g_rio_coid);
            g_rio_coid = -1;
        }
    }
    pthread_mutex_unlock(&g_rio_lock);
}

static void event(int level, const char *fmt, ...)
{
    uint8_t buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf((char *)buf + 1, sizeof buf - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof buf - 2) n = (int)sizeof buf - 2;
    buf[0] = (uint8_t)level;
    to_sim(SIM_EVENT, buf, (uint32_t)n + 1);
    printf("supervisor: %s\n", (char *)buf + 1);
    plog(level == SIM_EVENT_ALARM ? SLOG2_ERROR : level == SIM_EVENT_WARN ? SLOG2_WARNING : SLOG2_INFO,
         (char *)buf + 1);
}

/* ---- black box ------------------------------------------------------------ */

static bb_shm_t *g_bb;
static uint32_t g_bb_seq, g_bb_saved;
static uint64_t g_bb_due, g_bb_last;           /* save pending at g_bb_due */
static char g_bb_reason[96];
static pthread_mutex_t g_bb_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_bb_cond = PTHREAD_COND_INITIALIZER;
static bb_rec_t g_bb_copy[BB_N];
static bb_file_hdr_t g_bb_hdr;
static int g_bb_busy;

static void bb_open(void)
{
    int fd = shm_open(BB_SHM_NAME, O_RDWR | O_CREAT, 0600);
    if (fd < 0 || ftruncate(fd, sizeof(bb_shm_t)) < 0) {
        perror("supervisor: black box shm");
        if (fd >= 0) close(fd);
        return;
    }
    void *m = mmap(NULL, sizeof(bb_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED)
        return;
    g_bb = m;
    if (g_bb->magic != BB_MAGIC || g_bb->rec_size != sizeof(bb_rec_t)) {
        memset(g_bb, 0, sizeof *g_bb);
        g_bb->rec_size = sizeof(bb_rec_t);
        g_bb->magic = BB_MAGIC;
    }
    /* Number new files after the ones already there. */
    mkdir("/data/prudence", 0755);
    mkdir(BB_DIR, 0700);
    DIR *d = opendir(BB_DIR);
    if (d) {
        struct dirent *e;
        unsigned n;
        while ((e = readdir(d)) != NULL)
            if (sscanf(e->d_name, "bb_%u.pbb", &n) == 1 && n > g_bb_seq)
                g_bb_seq = n;
        closedir(d);
    }
}

/* Ask for a save of the last BB_N cycles, a little after the event so the
 * reaction is on record too. Events close together share one save. */
static void bb_request(uint64_t t, const char *reason)
{
    if (!g_bb || g_bb_due || (g_bb_last && t - g_bb_last < BB_GAP_MS * 1000000ull))
        return;
    g_bb_due = t + BB_AFTER_MS * 1000000ull;
    snprintf(g_bb_reason, sizeof g_bb_reason, "%s", reason);
}

/* Copy the ring (fast, at our priority); a low-priority thread writes it. */
static void bb_snapshot(uint64_t t)
{
    pthread_mutex_lock(&g_bb_lock);
    if (g_bb_busy) {
        pthread_mutex_unlock(&g_bb_lock);
        return;
    }
    uint32_t head = __atomic_load_n(&g_bb->head, __ATOMIC_ACQUIRE);
    uint32_t count = head < BB_N ? head : BB_N;
    for (uint32_t i = 0; i < count; i++)
        g_bb_copy[i] = g_bb->rec[(head - count + i) % BB_N];
    memset(&g_bb_hdr, 0, sizeof g_bb_hdr);
    g_bb_hdr.magic = BB_MAGIC;
    g_bb_hdr.rec_size = sizeof(bb_rec_t);
    g_bb_hdr.count = count;
    g_bb_hdr.seq = ++g_bb_seq;
    g_bb_hdr.t_ns = t;
    snprintf(g_bb_hdr.reason, sizeof g_bb_hdr.reason, "%s", g_bb_reason);
    g_bb_busy = 1;
    pthread_cond_signal(&g_bb_cond);
    pthread_mutex_unlock(&g_bb_lock);
}

static void *bb_writer(void *arg)
{
    (void)arg;
    struct sched_param sp = { .sched_priority = PRIO_LOGGER };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    for (;;) {
        pthread_mutex_lock(&g_bb_lock);
        while (!g_bb_busy)
            pthread_cond_wait(&g_bb_cond, &g_bb_lock);
        pthread_mutex_unlock(&g_bb_lock);

        char path[128];
        snprintf(path, sizeof path, BB_DIR "/bb_%04u.pbb", g_bb_hdr.seq);
        int ok = 0;
        int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0600);
        if (fd >= 0) {
            size_t n = sizeof(bb_rec_t) * g_bb_hdr.count;
            ok = write(fd, &g_bb_hdr, sizeof g_bb_hdr) == (ssize_t)sizeof g_bb_hdr &&
                 write(fd, g_bb_copy, n) == (ssize_t)n;
            close(fd);
        }
        if (g_bb_hdr.seq > BB_KEEP) {
            char old[128];
            snprintf(old, sizeof old, BB_DIR "/bb_%04u.pbb", g_bb_hdr.seq - BB_KEEP);
            unlink(old);
        }
        if (ok) {
            g_bb_saved++;
            event(SIM_EVENT_INFO, "BLACK BOX #%u saved: %.1f s before \"%s\" -> %s", g_bb_hdr.seq,
                  g_bb_hdr.count / 100.0, g_bb_hdr.reason, path);
        } else {
            event(SIM_EVENT_WARN, "black box save failed: %s", strerror(errno));
        }
        pthread_mutex_lock(&g_bb_lock);
        g_bb_busy = 0;
        pthread_mutex_unlock(&g_bb_lock);
    }
    return NULL;
}

/* ---- AI models ------------------------------------------------------------ */

#define MODEL_BYTES (sizeof(model_hdr_t) + MLP_NFLOATS * sizeof(float))

static model_shm_t *g_model;           /* what the AI reads                 */
static uint8_t *g_prev;                /* the model before the current one  */
static uint32_t g_prev_size;           /* 0 = built-in                      */
static uint32_t g_model_id, g_prev_id; /* 0 = built-in                      */
static char g_model_info[96] = "built-in";
static int g_probation;
static float g_base_reject = -1.0f;    /* previous model's reject rate      */
static uint8_t g_verdicts[VERDICT_RING];
static uint32_t g_nverdicts, g_model_rollbacks, g_model_loads, g_model_refused;

static void model_open(void)
{
    size_t size = sizeof(model_shm_t) + MODEL_BYTES;
    int fd = shm_open(MODEL_SHM_NAME, O_RDWR | O_CREAT, 0644);
    if (fd < 0 || ftruncate(fd, (off_t)size) < 0) {
        perror("supervisor: model shm");
        if (fd >= 0) close(fd);
        return;
    }
    fchmod(fd, 0644);   /* readable by the AI, writable by us only */
    void *m = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED)
        return;
    g_model = m;
    seq_write_begin(&g_model->seq);
    g_model->size = 0;        /* built-in until a signed model is loaded */
    g_model->generation++;
    seq_write_end(&g_model->seq);
    g_prev = malloc(MODEL_BYTES);
}

static void model_publish(const uint8_t *data, uint32_t size)
{
    seq_write_begin(&g_model->seq);
    if (size)
        memcpy(g_model->data, data, size);
    g_model->size = size;
    g_model->generation++;
    seq_write_end(&g_model->seq);
}

static float reject_rate(uint32_t last)
{
    uint32_t n = g_nverdicts < last ? g_nverdicts : last, rej = 0;
    for (uint32_t i = 0; i < n; i++)
        rej += g_verdicts[(g_nverdicts - 1 - i) % VERDICT_RING] == 0;
    return n ? (float)rej / (float)n : -1.0f;
}

/* ECDSA P-256 / SHA-256 over the whole file, with the key built into us. */
static int signature_ok(const uint8_t *data, size_t size, const uint8_t *sig, size_t sigsize, char *why, size_t wl)
{
    qcrypto_ctx_t *ctx = NULL, *kctx = NULL;
    qcrypto_key_t *key = NULL;
    int status = 0, rc;
    if ((rc = qcrypto_signature_request("ecdsa-with-sha256", NULL, 0, &ctx)) != QCRYPTO_R_EOK) {
        snprintf(why, wl, "qcrypto: no ecdsa-with-sha256 (%d)", rc);
        return 0;
    }
    /* Keys load through a context of their own algorithm (EC). */
    rc = qcrypto_keygen_request("ec", NULL, 0, &kctx);
    if (rc == QCRYPTO_R_EOK)
        rc = qcrypto_pubkey_from_mem(kctx, &key, (const uint8_t *)MODEL_PUBKEY_PEM, sizeof MODEL_PUBKEY_PEM - 1,
                                     QCRYPTO_KEY_FMT_PEM);
    if (rc == QCRYPTO_R_EOK) {
        qcrypto_signature_args_t a;
        memset(&a, 0, sizeof a);
        a.mode = QCRYPTO_SIGNATURE_VERIFY;
        rc = qcrypto_signature_init(ctx, key, &a);
    }
    if (rc == QCRYPTO_R_EOK)
        rc = qcrypto_signature_verify_oneshot(ctx, data, size, sig, sigsize, &status);
    if (key) qcrypto_release_key(key);
    if (kctx) qcrypto_release_ctx(kctx);
    qcrypto_release_ctx(ctx);
    if (rc != QCRYPTO_R_EOK) {
        snprintf(why, wl, "signature check failed (qcrypto %d)", rc);
        return 0;
    }
    if (!status) {
        snprintf(why, wl, "BAD SIGNATURE");
        return 0;
    }
    return 1;
}

static int read_file(const char *path, uint8_t *buf, size_t cap, size_t *got)
{
    int fd = open(path, O_RDONLY);
    if (fd < 0)
        return -1;
    struct stat sb;
    if (fstat(fd, &sb) != 0 || !S_ISREG(sb.st_mode) || (size_t)sb.st_size > cap) {
        close(fd);
        errno = EFBIG;
        return -1;
    }
    ssize_t n = read(fd, buf, (size_t)sb.st_size);
    close(fd);
    if (n != sb.st_size)
        return -1;
    *got = (size_t)n;
    return 0;
}

/* Returns 1 if loaded; text says what happened either way. */
static int model_load(const char *path, char *text, size_t tl)
{
    static uint8_t buf[MODEL_BYTES + 1];
    uint8_t sig[256];
    size_t size = 0, sigsize = 0;
    char why[96], sigpath[300];
    if (!g_model) {
        snprintf(text, tl, "no model shared memory");
        return 0;
    }
    if (path[0] != '/' || read_file(path, buf, sizeof buf, &size) != 0) {
        snprintf(text, tl, "cannot read %.120s: %s", path, strerror(errno));
        return 0;
    }
    snprintf(sigpath, sizeof sigpath, "%s.sig", path);
    if (read_file(sigpath, sig, sizeof sig, &sigsize) != 0) {
        g_model_refused++;
        snprintf(text, tl, "REFUSED %.120s: no signature (%s)", path, strerror(errno));
        return 0;
    }
    if (!signature_ok(buf, size, sig, sigsize, why, sizeof why)) {
        g_model_refused++;
        snprintf(text, tl, "REFUSED %.120s: %s", path, why);
        return 0;
    }
    /* Signed, but check it as if it were not: the AI will read it. */
    model_hdr_t h;
    memcpy(&h, buf, sizeof h);
    if (size != MODEL_BYTES || h.magic != MODEL_MAGIC || h.version != MODEL_VERSION || h.nin != MLP_NET_NIN ||
        h.h1 != MLP_NET_H1 || h.h2 != MLP_NET_H2 || h.nout != MLP_NET_NOUT || h.nfloats != MLP_NFLOATS ||
        h.model_id == 0 || memchr(h.info, 0, sizeof h.info) == NULL) {
        g_model_refused++;
        snprintf(text, tl, "REFUSED %.120s: wrong format or network shape", path);
        return 0;
    }
    const float *w = (const float *)(buf + sizeof h);
    for (size_t i = 0; i < MLP_NFLOATS; i++)
        if (!isfinite(w[i]) || fabsf(w[i]) > 1000.0f) {
            g_model_refused++;
            snprintf(text, tl, "REFUSED %.120s: weight %zu out of range", path, i);
            return 0;
        }

    /* Keep the current model for rollback, then swap. */
    float base = reject_rate(VERDICT_RING);
    if (g_model->size && g_prev)
        memcpy(g_prev, g_model->data, g_model->size);
    g_prev_size = g_model->size;
    g_prev_id = g_model_id;
    model_publish(buf, (uint32_t)size);
    g_model_id = h.model_id;
    snprintf(g_model_info, sizeof g_model_info, "%s", h.info);
    g_base_reject = base;
    g_nverdicts = 0;
    g_probation = 1;
    g_model_loads++;
    snprintf(text, tl, "model %u loaded (signature OK): \"%s\"; on probation for %d AI paths",
             h.model_id, h.info, PROBATION_N);
    return 1;
}

static void model_rollback(const char *why)
{
    uint32_t bad = g_model_id;
    model_publish(g_prev, g_prev_size);
    g_model_id = g_prev_id;
    if (g_prev_size) {
        model_hdr_t h;
        memcpy(&h, g_prev, sizeof h);
        snprintf(g_model_info, sizeof g_model_info, "%s", h.info);
    } else {
        snprintf(g_model_info, sizeof g_model_info, "built-in");
    }
    g_prev_size = 0;          /* one step back only; the built-in is the floor */
    g_prev_id = 0;
    g_probation = 0;
    g_nverdicts = 0;
    g_model_rollbacks++;
    char back[48];
    if (g_model_id)
        snprintf(back, sizeof back, "model %u", g_model_id);
    else
        snprintf(back, sizeof back, "the built-in network");
    event(SIM_EVENT_ALARM, "MODEL ROLLBACK: model %u %s -> back to %s", bad, why, back);
    bb_request(now_ns(), "model rollback");
}

static void on_verdict(int accepted)
{
    g_verdicts[g_nverdicts % VERDICT_RING] = (uint8_t)(accepted != 0);
    g_nverdicts++;
    if (!g_probation || g_nverdicts < PROBATION_N)
        return;
    float rate = reject_rate(PROBATION_N);
    /* 20 paths at a ~15% base rate give a spread of about 8%: base + 20%
     * is 2.5 spreads above it, so a good model is not rolled back by chance. */
    float limit = fmaxf(0.35f, (g_base_reject >= 0 ? g_base_reject : 0.2f) + 0.2f);
    if (rate > limit) {
        char why[96];
        snprintf(why, sizeof why, "failed probation: %.0f%% of its paths unsafe (limit %.0f%%)",
                 rate * 100.0f, limit * 100.0f);
        model_rollback(why);
    } else {
        g_probation = 0;
        event(SIM_EVENT_INFO, "model %u passed probation: %.0f%% of %d paths rejected (limit %.0f%%)",
              g_model_id, rate * 100.0f, PROBATION_N, limit * 100.0f);
    }
}

/* ---- AI priority firewall and CPU budget ------------------------------------ */

static int g_ai_procfd = -1;
static pid_t g_ai_procpid;
static uint64_t g_ai_cpu0, g_ai_wall0;      /* start of the CPU window */
static float g_ai_cpu_pct;
static uint32_t g_ai_kills_prio, g_ai_kills_cpu;
static int g_ai_fw_killed;                  /* the next AI death was our kill */
static int g_ai_dying;                      /* SIGKILL sent: stop watching it */

static uint64_t proc_cpu_ns(pid_t pid)
{
    clockid_t cid;
    struct timespec ts;
    if (clock_getcpuclockid(pid, &cid) != 0 || clock_gettime(cid, &ts) != 0)
        return 0;
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void ai_kill(const char *fmt, ...)
{
    char why[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(why, sizeof why, fmt, ap);
    va_end(ap);
    /* Kill first, report after: reporting goes out over the network, which
     * the AI may be starving right now. */
    kill(P[PROC_AI].pid, SIGKILL);
    g_ai_dying = 1;
    g_ai_fw_killed = 1;
    bb_request(now_ns(), why);
    event(SIM_EVENT_ALARM, "%s -> ai_planner killed", why);
}

/* Every 20 ms: the priority of every AI thread. */
static void ai_watch_prio(void)
{
    pid_t pid = P[PROC_AI].pid;
    if (pid <= 0)
        return;
    if (g_ai_procpid != pid) {
        if (g_ai_procfd >= 0) close(g_ai_procfd);
        char path[64];
        snprintf(path, sizeof path, "/proc/%d/as", pid);
        g_ai_procfd = open(path, O_RDONLY);
        g_ai_procpid = pid;
    }
    if (g_ai_procfd < 0 || g_ai_dying)
        return;
    /* A process being torn down has its threads raised to finish the job:
     * that is the kernel, not the AI. */
    procfs_info pi;
    if (devctl(g_ai_procfd, DCMD_PROC_INFO, &pi, sizeof pi, NULL) != EOK ||
        (pi.flags & (_NTO_PF_TERMING | _NTO_PF_ZOMBIE)))
        return;
    procfs_status st;
    for (int tid = 1;; tid = st.tid + 1) {
        memset(&st, 0, sizeof st);
        st.tid = tid;
        if (devctl(g_ai_procfd, DCMD_PROC_TIDSTATUS, &st, sizeof st, NULL) != EOK || st.tid < tid)
            break;
        if (st.state != STATE_DEAD && st.real_priority > PRIO_AI) {
            g_ai_kills_prio++;
            ai_kill("PRIORITY ESCALATION: AI thread %d raised itself to priority %d (allowed %d)",
                    (int)st.tid, st.real_priority, PRIO_AI);
            return;
        }
    }
}

/* Every 100 ms: CPU time over the window. */
static void ai_watch_cpu(uint64_t t)
{
    pid_t pid = P[PROC_AI].pid;
    if (pid <= 0) {
        g_ai_wall0 = 0;
        return;
    }
    uint64_t cpu = proc_cpu_ns(pid);
    if (!g_ai_wall0 || g_ai_procpid != pid || cpu < g_ai_cpu0) {
        g_ai_wall0 = t;
        g_ai_cpu0 = cpu;
        return;
    }
    uint64_t wall = t - g_ai_wall0;
    if (wall < 200000000ull)
        return;
    g_ai_cpu_pct = 100.0f * (float)(cpu - g_ai_cpu0) / (float)wall;
    if (wall >= AI_CPU_WINDOW_MS * 1000000ull) {
        if (g_ai_cpu_pct > AI_CPU_BUDGET_PCT) {
            g_ai_kills_cpu++;
            ai_kill("CPU BUDGET: AI used %.0f%% of a CPU for %d s (budget %d%%)", g_ai_cpu_pct,
                    AI_CPU_WINDOW_MS / 1000, AI_CPU_BUDGET_PCT);
        }
        g_ai_wall0 = t;
        g_ai_cpu0 = cpu;
    }
}

/* ---- processes ------------------------------------------------------------- */

static int start_proc(int id)
{
    proc_t *p = &P[id];
    char path[256], log[128];
    snprintf(path, sizeof path, "%s/%s", g_bin, p->name);
    snprintf(log, sizeof log, "/tmp/%s.log", p->name);

    char *argv[32];
    int argc = 0;
    argv[argc++] = path;
    if (id == PROC_ROVER_IO && g_demo)
        argv[argc++] = "-D";
    if (id == PROC_AI)
        for (int i = 0; i < g_ai_argc && argc < 31; i++)
            argv[argc++] = g_ai_args[i];
    argv[argc] = NULL;

    /* We open the log, not the child: the AI starts as uid 1000 and could
     * not open a log file root created. */
    int logfd = open(log, O_WRONLY | O_CREAT | O_APPEND, 0644);
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    if (logfd >= 0) {
        posix_spawn_file_actions_adddup2(&fa, logfd, 1);
        posix_spawn_file_actions_adddup2(&fa, logfd, 2);
    }
    posix_spawnattr_t at;
    posix_spawnattr_init(&at);
    /* Under a security policy every process gets its own type, derived from
     * ours and its name (derive_type rules in qnx/image/prudence.secpol): the
     * kernel then decides which channels it may connect to. Without a policy
     * this does nothing. */
    secpol_posix_spawnattr_settypeid(NULL, &at, p->name, 0);
    if (id == PROC_AI) {
        /* The AI never runs one instruction as root: it starts as uid/gid
         * 1000, at its own low priority (a child would inherit our 72, which
         * the firewall would see as an escalation). */
        struct sched_param sp = { .sched_priority = PRIO_AI };
        posix_spawnattr_setschedpolicy(&at, SCHED_FIFO);
        posix_spawnattr_setschedparam(&at, &sp);
        posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSCHEDULER | POSIX_SPAWN_SETSCHEDPARAM);
        posix_spawnattr_setcred(&at, AI_UID, AI_GID);
        uint32_t xf = 0;
        posix_spawnattr_getxflags(&at, &xf);
        posix_spawnattr_setxflags(&at, xf | POSIX_SPAWN_SETCRED);
    }
    pid_t pid;
    int rc = posix_spawn(&pid, path, &fa, &at, argv, environ);
    posix_spawnattr_destroy(&at);
    posix_spawn_file_actions_destroy(&fa);
    if (logfd >= 0)
        close(logfd);
    if (rc != 0) {
        event(SIM_EVENT_ALARM, "cannot start %s: %s", p->name, strerror(rc));
        return -1;
    }
    p->pid = pid;
    if (id == PROC_AI) g_ai_dying = 0;
    p->started = now_ns();
    p->last_hb = 0;
    p->restart_at = 0;
    printf("supervisor: started %s pid %d\n", p->name, pid);
    return 0;
}

static void *waiter_thread(void *arg)
{
    int self = *(int *)arg;
    for (;;) {
        int st;
        pid_t pid = waitpid(-1, &st, 0);
        if (pid > 0) {
            int code = WIFSIGNALED(st) ? -WTERMSIG(st) : WEXITSTATUS(st);
            /* value carries pid; the exit code goes in a second pulse code-free way: log it here */
            printf("supervisor: pid %d ended (%s %d)\n", pid, code < 0 ? "signal" : "exit", code < 0 ? -code : code);
            MsgSendPulse(self, PRIO_SUPERVISOR, PULSE_CHILD, pid);
        } else if (errno == ECHILD) {
            sleep(1);
        }
    }
    return NULL;
}

static void on_child(pid_t pid)
{
    for (int id = 0; id < PROC_COUNT; id++) {
        proc_t *p = &P[id];
        if (p->pid != pid)
            continue;
        p->pid = 0;
        if (id == PROC_MOTOR_RM) {
            /* The latch died with it: open the new one and latch again if needed. */
            if (g_motor_fd >= 0) close(g_motor_fd);
            g_motor_fd = -1;
            g_latched = 0;
        }
        uint64_t t = now_ns();
        if (t - p->window_start > RESTART_WINDOW_MS * 1000000ull) {
            p->window_start = t;
            p->window_restarts = 0;
        }
        if (++p->window_restarts > MAX_RESTARTS) {
            p->gave_up = 1;
            event(SIM_EVENT_ALARM, "%s keeps dying: not restarting", p->name);
            return;
        }
        p->restarts++;
        p->restart_at = t + RESTART_DELAY_MS * 1000000ull;
        if (id == PROC_AI && g_ai_fw_killed) {
            /* Quarantine: a misbehaving AI does not come straight back. */
            g_ai_fw_killed = 0;
            p->restart_at = t + AI_QUARANTINE_MS * 1000000ull;
            event(SIM_EVENT_WARN, "ai_planner quarantined for %d s; the rover drives on the trusted planner",
                  AI_QUARANTINE_MS / 1000);
        }
        if (p->critical) {
            /* Stop until the new copy is up and healthy, even if it comes back
             * faster than the other safety nets would notice. */
            g_recover_until = p->restart_at + 500000000ull;
            snprintf(g_recover_why, sizeof g_recover_why, "%s RESTARTING", p->name);
            char why[64];
            snprintf(why, sizeof why, "%s died", p->name);
            bb_request(t, why);
        }
        event(SIM_EVENT_ALARM, "%s died -> restarting (#%d)", p->name, p->restarts);
        return;
    }
}

static int motor_estop(uint32_t on)
{
    if (g_motor_fd < 0)
        g_motor_fd = open(MOTOR_DEV, O_RDONLY);
    if (g_motor_fd < 0)
        return -1;
    int rc = devctl(g_motor_fd, DCMD_MOTOR_ESTOP, &on, sizeof on, NULL);
    if (rc != EOK) {
        close(g_motor_fd);
        g_motor_fd = -1;
        return -1;
    }
    return 0;
}

static void check(uint64_t t, uint32_t tick)
{
    /* Restarts that are due. */
    for (int id = 0; id < PROC_COUNT; id++)
        if (!P[id].pid && !P[id].gave_up && P[id].restart_at && t >= P[id].restart_at)
            start_proc(id);

    /* Hung processes. */
    int all_up = 1;
    for (int id = 0; id < PROC_COUNT; id++) {
        proc_t *p = &P[id];
        if (!p->pid) {
            if (p->critical) all_up = 0;
            continue;
        }
        uint64_t ref = p->last_hb ? p->last_hb : p->started + GRACE_MS * 1000000ull;
        if (t > ref && (t - ref) / 1000000u > (uint64_t)p->hb_ms) {
            event(SIM_EVENT_ALARM, "%s hung (no heartbeat for %llu ms) -> kill",
                  p->name, (unsigned long long)((t - ref) / 1000000u));
            kill(p->pid, SIGKILL);
            if (id == PROC_AI) g_ai_dying = 1;
            p->last_hb = t; /* do not re-kill before the death pulse */
        }
        if (p->critical && !p->last_hb) all_up = 0;
    }

    /* The untrusted AI's priorities and CPU time. */
    if (tick % 2 == 0)
        ai_watch_prio();
    if (tick % 10 == 0)
        ai_watch_cpu(t);

    /* Sensor freshness. */
    const char *why = NULL;
    uint64_t scan_age = 0;
    if (g_sens && g_sens->link_up && g_sens->state_rx_ns) {
        /* rover_io stamps these on another CPU while we run: a stamp newer
         * than t is fresh, not 584 years old (unsigned wrap). */
        uint64_t srx = g_sens->state_rx_ns, crx = g_sens->scan_rx_ns;
        uint64_t sa = t > srx ? (t - srx) / 1000000u : 0;
        scan_age = crx && t > crx ? (t - crx) / 1000000u : 0;
        if (sa > STALE_MS) why = "STATE STALE";
        else if (scan_age > STALE_MS) why = "SENSOR FROZEN";
    }
    if (!why && P[PROC_VERIFIER].pid == 0) why = "VERIFIER DOWN";
    if (!why && P[PROC_PERCEPTION].pid == 0) why = "PERCEPTION DOWN";
    if (!why && t < g_recover_until) why = g_recover_why;

    if (why) {
        g_healthy_since = 0;
        if (!g_latched && motor_estop(1) == 0) {
            g_latched = 1;
            g_estops++;
            tev(TEV_ESTOP, 1, (int)g_estops);
            snprintf(g_estop_reason, sizeof g_estop_reason, "%s", why);
            if (strcmp(why, "SENSOR FROZEN") == 0)
                event(SIM_EVENT_ALARM, "E-STOP: %s (last scan %llu ms ago)", why, (unsigned long long)scan_age);
            else
                event(SIM_EVENT_ALARM, "E-STOP: %s", why);
            char r[120];
            snprintf(r, sizeof r, "E-STOP: %s", why);
            bb_request(t, r);
        }
    } else if (g_latched && all_up) {
        if (!g_healthy_since)
            g_healthy_since = t;
        else if ((t - g_healthy_since) / 1000000u > HEALTHY_MS && motor_estop(0) == 0) {
            g_latched = 0;
            tev(TEV_ESTOP, 0, (int)g_estops);
            event(SIM_EVENT_INFO, "healthy for %d ms: e-stop released", HEALTHY_MS);
        }
    }

    /* Black box save that is due. */
    if (g_bb_due && t >= g_bb_due) {
        g_bb_due = 0;
        g_bb_last = t;
        bb_snapshot(t);
    }

    if (tick % 25 == 0) {
        char st[600];
        int k = snprintf(st, sizeof st, "supervisor=%s;estops=%u (last: %s);restarts=",
                         g_latched ? "E-STOP" : "OK", g_estops, g_estop_reason);
        for (int id = 0; id < PROC_COUNT && k < (int)sizeof st - 32; id++)
            k += snprintf(st + k, sizeof st - (size_t)k, "%s%s %d%s", id ? ", " : "", P[id].name,
                          P[id].restarts, P[id].pid ? "" : (P[id].gave_up ? " DOWN" : " (starting)"));
        float rr = reject_rate(g_probation ? PROBATION_N : VERDICT_RING);
        k += snprintf(st + k, sizeof st - (size_t)k,
                      ";ai_cpu=%.1f%% (budget %d%%);ai_firewall_kills=%u priority, %u cpu;"
                      "model=%s%u (%s)%s;model_reject=%.0f%%;model_stats=%u loaded, %u refused, %u rolled back;"
                      "blackbox=%u saved",
                      g_ai_cpu_pct, AI_CPU_BUDGET_PCT, g_ai_kills_prio, g_ai_kills_cpu,
                      g_model_id ? "" : "built-in ", g_model_id, g_model_info,
                      g_probation ? " PROBATION" : "", rr < 0 ? 0.0f : rr * 100.0f,
                      g_model_loads, g_model_refused, g_model_rollbacks, g_bb_saved);
        if (k > (int)sizeof st - 1) k = (int)sizeof st - 1;
        to_sim(SIM_STATUS, st, (uint32_t)k);
    }
}

static int client_is_root(int scoid)
{
    struct _client_info ci;
    return ConnectClientInfo(scoid, &ci, 0) != -1 && ci.cred.euid == 0;
}

typedef union {
    uint16_t type;
    struct _pulse pulse;
    sup_model_msg_t model;
    uint8_t raw[512];
} sup_msg_t;

/* One client message or pulse, with g_sup held. */
static void handle(rcvid_t rcvid, const struct _msg_info *info, sup_msg_t *msg)
{
    if (rcvid == 0) {
        switch (msg->pulse.code) {
        case PULSE_HEARTBEAT:
            if (msg->pulse.value.sival_int >= 0 && msg->pulse.value.sival_int < PROC_COUNT)
                P[msg->pulse.value.sival_int].last_hb = now_ns();
            break;
        case PULSE_CHILD:
            on_child((pid_t)msg->pulse.value.sival_int);
            break;
        case PULSE_AI_VERDICT: {
            /* Only from the verifier we started. */
            struct _client_info ci;
            if (ConnectClientInfo(msg->pulse.scoid, &ci, 0) != -1 && ci.pid == P[PROC_VERIFIER].pid)
                on_verdict(msg->pulse.value.sival_int);
            break;
        }
        case _PULSE_CODE_DISCONNECT:
            ConnectDetach(msg->pulse.scoid);
            break;
        }
        return;
    }
    if (msg->type == _IO_CONNECT)
        MsgReply(rcvid, EOK, NULL, 0);
    else if (msg->type == SUP_MSG_KILL_AI) {
        /* Demo control relayed by rover_io: same effect as `slay ai_planner`. */
        if (!client_is_root(info->scoid)) {
            MsgError(rcvid, EPERM);
        } else {
            if (P[PROC_AI].pid > 0) {
                event(SIM_EVENT_ALARM, "demo: killing ai_planner (pid %d)", P[PROC_AI].pid);
                kill(P[PROC_AI].pid, SIGKILL);
                g_ai_dying = 1;
            }
            MsgReply(rcvid, EOK, NULL, 0);
        }
    } else if (msg->type == SUP_MSG_MODEL && info->msglen == sizeof(sup_model_msg_t)) {
        sup_model_reply_t r;
        memset(&r, 0, sizeof r);
        if (!client_is_root(info->scoid)) {
            MsgError(rcvid, EPERM);
            return;
        }
        msg->model.path[sizeof msg->model.path - 1] = 0;
        if (msg->model.cmd == MODEL_CMD_LOAD) {
            r.ok = model_load(msg->model.path, r.text, sizeof r.text);
            event(r.ok ? SIM_EVENT_INFO : SIM_EVENT_ALARM, "%s", r.text);
        } else if (msg->model.cmd == MODEL_CMD_ROLLBACK) {
            if (!g_model_id) {
                snprintf(r.text, sizeof r.text, "running the built-in network: nothing to roll back");
            } else {
                model_rollback("rolled back by operator");
                r.ok = 1;
                snprintf(r.text, sizeof r.text, "rolled back; now %s %u", g_model_id ? "model" : "built-in",
                         g_model_id);
            }
        } else if (msg->model.cmd == MODEL_CMD_STATUS) {
            float rr = reject_rate(g_probation ? PROBATION_N : VERDICT_RING);
            r.ok = 1;
            snprintf(r.text, sizeof r.text, "model %u (%s)%s, %u AI paths judged, %.0f%% rejected; "
                     "%u loaded, %u refused, %u rolled back",
                     g_model_id, g_model_info, g_probation ? " ON PROBATION" : "", g_nverdicts,
                     rr < 0 ? 0.0f : rr * 100.0f, g_model_loads, g_model_refused, g_model_rollbacks);
        } else {
            MsgError(rcvid, EINVAL);
            return;
        }
        MsgReply(rcvid, EOK, &r, sizeof r);
    } else if (msg->type == SUP_MSG_HEARTBEAT && info->msglen == sizeof(sup_heartbeat_t)) {
        sup_heartbeat_t hb;
        memcpy(&hb, msg, sizeof hb);
        /* Only the process we started for that slot may refresh it. */
        if (hb.id < PROC_COUNT && P[hb.id].pid == info->pid) {
            P[hb.id].last_hb = now_ns();
            MsgReply(rcvid, EOK, NULL, 0);
        } else {
            MsgError(rcvid, EPERM);
        }
    } else
        MsgError(rcvid, ENOSYS);
}

static void *msg_thread(void *arg)
{
    name_attach_t *att = arg;
    static sup_msg_t msg;
    for (;;) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1)
            continue;
        pthread_mutex_lock(&g_sup);
        handle(rcvid, &info, &msg);
        pthread_mutex_unlock(&g_sup);
    }
    return NULL;
}

int main(int argc, char **argv)
{
    int opt;
    while ((opt = getopt(argc, argv, "d:D")) != -1) {
        if (opt == 'd') g_bin = optarg;
        else if (opt == 'D') g_demo = 1;
        else { fprintf(stderr, "usage: supervisor [-d bin_dir] [-D] [-- ai_planner args]\n"); return 2; }
    }
    g_ai_args = argv + optind;
    g_ai_argc = argc - optind;
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);
    plog_init("supervisor");
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&g_sup, &ma);

    struct sched_param sp = { .sched_priority = PRIO_SUPERVISOR };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
        fprintf(stderr, "supervisor: priority: %s\n", strerror(rc));
    if (qcrypto_init(QCRYPTO_INIT_LAZY, NULL) != QCRYPTO_R_EOK)
        fprintf(stderr, "supervisor: qcrypto_init failed: signed models cannot be loaded\n");

    name_attach_t *att = name_attach(NULL, SUPERVISOR_NAME, 0);
    if (!att) {
        perror("supervisor: name_attach");
        return 1;
    }
    static int self;
    self = ConnectAttach(0, 0, att->chid, _NTO_SIDE_CHANNEL, 0);
    pthread_t wtid, btid;
    pthread_create(&wtid, NULL, waiter_thread, &self);

    bb_open();
    pthread_create(&btid, NULL, bb_writer, NULL);
    model_open();

    /* Start in order; each waits for the shared memory of the one before. */
    for (int id = 0; id < PROC_COUNT; id++) {
        start_proc(id);
        usleep(300000);
        if (id == PROC_ROVER_IO) {
            int fd = shm_open(SENSOR_SHM_NAME, O_RDONLY, 0);
            if (fd >= 0) {
                void *m = mmap(NULL, sizeof(sensor_shm_t), PROT_READ, MAP_SHARED, fd, 0);
                if (m != MAP_FAILED) g_sens = m;
                close(fd);
            }
        }
    }

    /* Client messages and pulses (heartbeats, deaths, verdicts, commands)
     * have a thread of their own, which runs at each client's priority
     * while it handles it. The checks run here, on a private channel at our
     * fixed priority: no client, however low or busy, can hold them back. */
    pthread_t mtid;
    pthread_create(&mtid, NULL, msg_thread, att);

    int tchid = ChannelCreate(_NTO_CHF_PRIVATE);
    int tself = ConnectAttach(0, 0, tchid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, tself, PRIO_SUPERVISOR, PULSE_TIMER, 0);
    timer_t tid;
    struct itimerspec its = { { 0, TICK_NS }, { 0, TICK_NS } };
    if (tchid == -1 || timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 || timer_settime(tid, 0, &its, NULL) == -1) {
        perror("supervisor: timer");
        return 1;
    }
    printf("supervisor: watching %d processes\n", PROC_COUNT);
    plogf(SLOG2_INFO, "watching %d processes, AI CPU budget %d%%", PROC_COUNT, AI_CPU_BUDGET_PCT);

    uint32_t tick = 0;
    for (;;) {
        struct _pulse pl;
        if (MsgReceivePulse(tchid, &pl, sizeof pl, NULL) == -1 || pl.code != PULSE_TIMER)
            continue;
        pthread_mutex_lock(&g_sup);
        check(now_ns(), ++tick);
        pthread_mutex_unlock(&g_sup);
    }
}
