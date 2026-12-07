/*
 * rover_io: the rover's hardware interface (trusted).
 *
 * Owns the single TCP link to the simulator, which stands in for the
 * rover's sensors and motor bus.
 *   - RX thread: validates every frame (Z3), publishes sensor data to the
 *     seqlocked shared memory /prudence_sensors, and pulses perception when
 *     a new scan arrives. It never blocks on a consumer.
 *   - Main thread: a QNX channel (name_attach "prudence/rover_io") that takes
 *     overlay frames from trusted processes and forwards them to the sim.
 *     It keeps the latest STATUS values of every process.
 *   - Status thread: the resource manager /dev/rover/status, a read-only
 *     text file with those values (`cat /dev/rover/status`). It supports
 *     select()/ionotify(): a client is told when the values change, as
 *     with PPS, so telemetry consumers (roverwatch, a science logger, a
 *     ground link) subscribe instead of polling and never touch control.
 *   - With -D (demo), SIM_DEMO frames from the sim may set the AI's attack
 *     mode or have the supervisor kill the AI. Without -D they are refused.
 *
 * Usage: rover_io [-p port] [-P priority] [-D]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "plog.h"
#include "prudence_ipc.h"

#define STATUS_DEV  "/dev/rover/status"
#define AI_MODE_FILE "/tmp/ai_mode"

static sensor_shm_t *g_shm;
static int g_demo;
static pthread_mutex_t g_tx_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_client = -1;      /* guarded by g_tx_lock */
static uint32_t g_tx_seq;      /* guarded by g_tx_lock */
static int g_perc_coid = -1;   /* RX thread only */
static int g_port = SIM_PORT;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void set_prio(int prio)
{
    struct sched_param sp = { .sched_priority = prio };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
        fprintf(stderr, "rover_io: priority %d: %s\n", prio, strerror(rc));
}

static int send_all(int fd, const void *buf, size_t n)
{
    const uint8_t *p = buf;
    while (n > 0) {
        ssize_t k = send(fd, p, n, 0);
        if (k < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        p += k;
        n -= (size_t)k;
    }
    return 0;
}

static int recv_all(int fd, void *buf, size_t n)
{
    uint8_t *p = buf;
    while (n > 0) {
        ssize_t k = recv(fd, p, n, 0);
        if (k == 0)
            return -1;
        if (k < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        p += k;
        n -= (size_t)k;
    }
    return 0;
}

/* Send one framed message to the sim. Returns 0, or -1 if there is no link. */
static int send_frame(uint16_t type, const void *payload, uint32_t len)
{
    int rc = -1;
    pthread_mutex_lock(&g_tx_lock);
    if (g_client >= 0) {
        sim_hdr_t h = { SIM_MAGIC, type, SIM_VERSION, g_tx_seq++, len };
        if (send_all(g_client, &h, sizeof h) == 0 && (len == 0 || send_all(g_client, payload, len) == 0))
            rc = 0;
        else
            shutdown(g_client, SHUT_RDWR); /* RX thread sees the error and cleans up */
    }
    pthread_mutex_unlock(&g_tx_lock);
    return rc;
}

static void notify_perception(uint32_t scan_count)
{
    if (g_perc_coid < 0) {
        g_perc_coid = name_open(PERCEPTION_NAME, 0);
        if (g_perc_coid < 0)
            return; /* not running yet: it will read the latest scan when it starts */
    }
    if (MsgSendPulse(g_perc_coid, PRIO_PERCEPTION, PULSE_SCAN, (int)scan_count) == -1) {
        name_close(g_perc_coid);
        g_perc_coid = -1;
    }
}

/* ---- demo controls (SIM_DEMO, only with -D) ------------------------------ */

static const char *const AI_MODES[] = { "normal", "naive", "rocks", "flood", "motor",
                                        "stale", "replay", "garbage", "hog", NULL };

static int handle_demo(const uint8_t *p, uint32_t len)
{
    char cmd[48];
    if (!g_demo || len == 0 || len >= sizeof cmd)
        return -1;
    memcpy(cmd, p, len);
    cmd[len] = 0;
    for (uint32_t i = 0; i < len; i++)
        if (!((cmd[i] >= 'a' && cmd[i] <= 'z') || cmd[i] == '_' || cmd[i] == '='))
            return -1;

    if (strncmp(cmd, "ai_mode=", 8) == 0) {
        const char *mode = cmd + 8;
        int known = 0;
        for (int i = 0; AI_MODES[i]; i++)
            known |= strcmp(mode, AI_MODES[i]) == 0;
        if (!known)
            return -1;
        /* Write then rename, so the AI never reads half a word. */
        FILE *f = fopen(AI_MODE_FILE ".tmp", "w");
        if (!f)
            return -1;
        fprintf(f, "%s\n", mode);
        fclose(f);
        chmod(AI_MODE_FILE ".tmp", 0644);
        if (rename(AI_MODE_FILE ".tmp", AI_MODE_FILE) != 0)
            return -1;
        printf("rover_io: demo: AI mode -> %s\n", mode);
        plogf(SLOG2_NOTICE, "demo: AI mode -> %s", mode);
        return 0;
    }
    if (strcmp(cmd, "kill_ai") == 0) {
        int coid = name_open(SUPERVISOR_NAME, 0);
        uint16_t m = SUP_MSG_KILL_AI;
        int rc = coid >= 0 ? MsgSend(coid, &m, sizeof m, NULL, 0) : -1;
        if (coid >= 0)
            name_close(coid);
        printf("rover_io: demo: kill AI -> %s\n", rc == -1 ? strerror(errno) : "ok");
        return rc == -1 ? -1 : 0;
    }
    return -1;
}

/* ---- latest STATUS values, served as /dev/rover/status ------------------- */

#define KV_MAX 64
static struct { char k[32]; char v[160]; } g_kv[KV_MAX];
static int g_nkv;
static pthread_mutex_t g_kv_lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t g_status_msgs, g_tx_frames;
static uint64_t g_start_ns;

/* Subscribers: select()/ionotify() on /dev/rover/status. g_status_gen bumps
 * on every update; each open remembers the generation it last read. */
static iofunc_notify_t g_notify[3];
static uint32_t g_status_gen;
static pthread_mutex_t g_notify_lock = PTHREAD_MUTEX_INITIALIZER;

typedef struct {
    iofunc_ocb_t hdr;          /* first: the iofunc layer sees only this */
    uint32_t     seen_gen;
} status_ocb_t;

/* Merge "k=v;k=v" (not NUL-terminated) into the table. */
static void status_merge(const char *text, uint32_t len)
{
    pthread_mutex_lock(&g_kv_lock);
    g_status_msgs++;
    uint32_t i = 0;
    while (i < len) {
        uint32_t s = i, eq = 0;
        while (i < len && text[i] != ';') {
            if (text[i] == '=' && !eq) eq = i;
            i++;
        }
        if (eq > s && eq - s < sizeof g_kv[0].k) {
            char k[32], v[160];
            memcpy(k, text + s, eq - s);
            k[eq - s] = 0;
            uint32_t vl = i - eq - 1 < sizeof v - 1 ? i - eq - 1 : sizeof v - 1;
            memcpy(v, text + eq + 1, vl);
            v[vl] = 0;
            int j = 0;
            while (j < g_nkv && strcmp(g_kv[j].k, k) != 0) j++;
            if (j < KV_MAX) {
                if (j == g_nkv) g_nkv++;
                snprintf(g_kv[j].k, sizeof g_kv[j].k, "%s", k);
                snprintf(g_kv[j].v, sizeof g_kv[j].v, "%s", v);
            }
        }
        i++;
    }
    pthread_mutex_unlock(&g_kv_lock);
    pthread_mutex_lock(&g_notify_lock);
    g_status_gen++;
    iofunc_notify_trigger(g_notify, 1, IOFUNC_NOTIFY_INPUT);
    pthread_mutex_unlock(&g_notify_lock);
}

static char g_status_text[8192];
static size_t g_status_len;

static void status_build(void)
{
    size_t n = 0, cap = sizeof g_status_text;
    uint64_t up = (now_ns() - g_start_ns) / 1000000000ull;
    n += (size_t)snprintf(g_status_text + n, cap - n,
        "PRUDENCE rover status (QNX)   uptime %llu s\n"
        "link              %s, %u scans, %u states in, %u frames out, %u rejected\n",
        (unsigned long long)up, g_shm->link_up ? "up" : "down", g_shm->scan_count,
        g_shm->state_count, g_tx_frames, g_shm->bad_frames);
    pthread_mutex_lock(&g_kv_lock);
    for (int i = 0; i < g_nkv && n < cap - 200; i++)
        n += (size_t)snprintf(g_status_text + n, cap - n, "%-17s %s\n", g_kv[i].k, g_kv[i].v);
    pthread_mutex_unlock(&g_kv_lock);
    g_status_len = n < cap ? n : cap - 1;
}

static int status_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int st = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (st != EOK)
        return st;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;
    iofunc_ocb_t *o = (iofunc_ocb_t *)ocb;
    if (o->offset == 0) {
        pthread_mutex_lock(&g_notify_lock);
        ((status_ocb_t *)ocb)->seen_gen = g_status_gen;
        pthread_mutex_unlock(&g_notify_lock);
        status_build();   /* a fresh snapshot for each read from the start */
    }
    size_t off = (size_t)o->offset, nbytes = 0;
    if (off < g_status_len)
        nbytes = g_status_len - off < msg->i.nbytes ? g_status_len - off : msg->i.nbytes;
    o->offset += nbytes;
    _IO_SET_READ_NBYTES(ctp, nbytes);
    SETIOV(ctp->iov, g_status_text + off, nbytes);
    return _RESMGR_NPARTS(nbytes > 0 ? 1 : 0);
}

/* Readable = changed since this client last read from the start. */
static int status_notify(resmgr_context_t *ctp, io_notify_t *msg, RESMGR_OCB_T *ocb)
{
    pthread_mutex_lock(&g_notify_lock);
    int trig = ((status_ocb_t *)ocb)->seen_gen != g_status_gen ? _NOTIFY_COND_INPUT : 0;
    int st = iofunc_notify(ctp, msg, g_notify, trig, NULL, NULL);
    pthread_mutex_unlock(&g_notify_lock);
    return st;
}

static int status_close(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb)
{
    pthread_mutex_lock(&g_notify_lock);
    iofunc_notify_remove(ctp, g_notify);
    pthread_mutex_unlock(&g_notify_lock);
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}

static IOFUNC_OCB_T *status_ocb_calloc(resmgr_context_t *ctp, IOFUNC_ATTR_T *attr)
{
    (void)ctp; (void)attr;
    status_ocb_t *o = calloc(1, sizeof *o);
    return o ? &o->hdr : NULL;
}

static void status_ocb_free(IOFUNC_OCB_T *ocb)
{
    free(ocb);
}

static void *status_thread(void *arg)
{
    (void)arg;
    set_prio(12);   /* telemetry: below everything that drives the rover */
    static resmgr_connect_funcs_t cf;
    static resmgr_io_funcs_t io;
    static iofunc_attr_t attr;
    static iofunc_funcs_t ocb_funcs = { .nfuncs = _IOFUNC_NFUNCS, .ocb_calloc = status_ocb_calloc,
                                       .ocb_free = status_ocb_free };
    static iofunc_mount_t mount;
    dispatch_t *dpp = dispatch_create();
    if (!dpp) {
        perror("rover_io: dispatch_create");
        return NULL;
    }
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cf, _RESMGR_IO_NFUNCS, &io);
    io.read = status_read;
    io.notify = status_notify;
    io.close_ocb = status_close;
    iofunc_attr_init(&attr, S_IFREG | 0444, NULL, NULL);
    mount.funcs = &ocb_funcs;
    attr.mount = &mount;
    IOFUNC_NOTIFY_INIT(g_notify);
    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;
    if (resmgr_attach(dpp, &rattr, STATUS_DEV, _FTYPE_ANY, 0, &cf, &io, &attr) == -1) {
        perror("rover_io: resmgr_attach " STATUS_DEV);
        return NULL;
    }
    printf("rover_io: %s ready\n", STATUS_DEV);
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            perror("rover_io: dispatch_block");
            return NULL;
        }
        dispatch_handler(ctp);
    }
}

/* Validate and publish one frame from the sim. Returns 0 if accepted. */
static int handle_frame(const sim_hdr_t *h, const uint8_t *p)
{
    uint64_t t = now_ns();
    switch (h->type) {
    case SIM_DEMO:
        return handle_demo(p, h->len);
    case SIM_HELLO: {
        if (h->len != sizeof(sim_hello_t))
            return -1;
        const sim_hello_t *m = (const void *)p;
        if (!(m->world_size_m > 1.0f && m->world_size_m < 10000.0f))
            return -1;
        seq_write_begin(&g_shm->seq);
        g_shm->world_seed = m->world_seed;
        g_shm->world_size_m = m->world_size_m;
        g_shm->reset_count++;
        seq_write_end(&g_shm->seq);
        printf("rover_io: hello, world seed %u, size %.0f m\n", m->world_seed, m->world_size_m);
        return 0;
    }
    case SIM_RESET: {
        if (h->len != sizeof(sim_reset_t))
            return -1;
        const sim_reset_t *m = (const void *)p;
        seq_write_begin(&g_shm->seq);
        g_shm->world_seed = m->world_seed;
        g_shm->reset_count++;
        seq_write_end(&g_shm->seq);
        printf("rover_io: reset, world seed %u\n", m->world_seed);
        return 0;
    }
    case SIM_STATE:
        if (h->len != sizeof(sim_state_t))
            return -1;
        seq_write_begin(&g_shm->seq);
        memcpy(&g_shm->state, p, sizeof(sim_state_t));
        g_shm->state_rx_ns = t;
        g_shm->state_count++;
        seq_write_end(&g_shm->seq);
        return 0;
    case SIM_POWER: {
        if (h->len != sizeof(sim_power_t))
            return -1;
        sim_power_t pw;
        memcpy(&pw, p, sizeof pw);
        /* Z3: plausible numbers only (a 2 kWh battery, a 1 kW load at most). */
        const float v[] = { pw.battery_wh, pw.battery_cap_wh, pw.solar_w, pw.load_w, pw.drive_w,
                            pw.sun_elev_deg, pw.dust_factor, pw.sol_hour, pw.night_load_w };
        for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++)
            if (!isfinite(v[i]))
                return -1;
        if (pw.battery_cap_wh <= 0.0f || pw.battery_cap_wh > 2000.0f || pw.battery_wh < 0.0f ||
            pw.battery_wh > pw.battery_cap_wh * 1.01f || pw.solar_w < 0.0f || pw.solar_w > 1000.0f ||
            pw.load_w < 0.0f || pw.load_w > 1000.0f || pw.drive_w < 0.0f || pw.drive_w > pw.load_w + 1.0f ||
            fabsf(pw.sun_elev_deg) > 90.0f || pw.dust_factor < 0.0f || pw.dust_factor > 1.0f ||
            pw.sol_hour < 0.0f || pw.sol_hour >= 24.7f || pw.night_load_w < 0.0f || pw.night_load_w > 500.0f)
            return -1;
        seq_write_begin(&g_shm->seq);
        g_shm->power = pw;
        g_shm->power_rx_ns = t;
        seq_write_end(&g_shm->seq);
        return 0;
    }
    case SIM_ORBITAL: {
        if (h->len < sizeof(sim_map_hdr_t))
            return -1;
        const sim_map_hdr_t *o = (const void *)p;
        /* Z3: a sane grid that covers at most a few km, labels in range. */
        if (o->w < 2 || o->h < 2 || o->w > SIM_ORBITAL_MAX_N || o->h > SIM_ORBITAL_MAX_N ||
            !(o->cell_m >= 0.25f && o->cell_m <= 50.0f) || !isfinite(o->x0) || !isfinite(o->y0) ||
            fabsf(o->x0) > 5000.0f || fabsf(o->y0) > 5000.0f ||
            h->len != sizeof(sim_map_hdr_t) + sizeof(sim_orbital_cell_t) * (uint32_t)o->w * o->h)
            return -1;
        const sim_orbital_cell_t *c = (const void *)(p + sizeof(sim_map_hdr_t));
        for (uint32_t k = 0; k < (uint32_t)o->w * o->h; k++)
            if (c[k].terrain >= SIM_TERRAIN_COUNT)
                return -1;
        seq_write_begin(&g_shm->seq);
        g_shm->orbital = *o;
        memcpy(g_shm->orb, c, sizeof(sim_orbital_cell_t) * (size_t)o->w * o->h);
        g_shm->orbital_count++;
        seq_write_end(&g_shm->seq);
        printf("rover_io: orbital map %ux%u cells of %.1f m\n", o->w, o->h, (double)o->cell_m);
        return 0;
    }
    case SIM_GOAL:
        if (h->len != sizeof(sim_goal_t))
            return -1;
        seq_write_begin(&g_shm->seq);
        memcpy(&g_shm->goal, p, sizeof(sim_goal_t));
        g_shm->goal_count++;
        seq_write_end(&g_shm->seq);
        return 0;
    case SIM_SCAN: {
        if (h->len < sizeof(sim_scan_hdr_t))
            return -1;
        const sim_scan_hdr_t *s = (const void *)p;
        if (s->n > SENSOR_MAX_POINTS || h->len != sizeof(sim_scan_hdr_t) + sizeof(sim_point_t) * s->n)
            return -1;
        const sim_point_t *pt = (const void *)(p + sizeof(sim_scan_hdr_t));
        for (uint32_t k = 0; k < s->n; k++)        /* Z3: labels must be in range */
            if (pt[k].terrain >= SIM_TERRAIN_COUNT)
                return -1;
        uint32_t count;
        seq_write_begin(&g_shm->seq);
        g_shm->scan = *s;
        memcpy(g_shm->pts, pt, sizeof(sim_point_t) * s->n);
        g_shm->scan_rx_ns = t;
        count = ++g_shm->scan_count;
        seq_write_end(&g_shm->seq);
        notify_perception(count);
        return 0;
    }
    default:
        return -1;
    }
}

static void *rx_thread(void *arg)
{
    (void)arg;
    set_prio(PRIO_ROVER_IO);
    static uint8_t payload[SIM_MAX_PAYLOAD];

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)g_port),
                             .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (srv < 0 || bind(srv, (struct sockaddr *)&a, sizeof a) < 0 || listen(srv, 1) < 0) {
        perror("rover_io: listen");
        exit(1);
    }
    printf("rover_io: waiting for the simulator on port %d\n", g_port);
    fflush(stdout);

    for (;;) {
        int fd = accept(srv, NULL, NULL);
        if (fd < 0) {
            if (errno != EINTR)
                perror("rover_io: accept");
            continue;
        }
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        pthread_mutex_lock(&g_tx_lock);
        g_client = fd;
        pthread_mutex_unlock(&g_tx_lock);
        g_shm->link_up = 1;
        printf("rover_io: simulator connected\n");
        plog(SLOG2_NOTICE, "simulator connected");
        fflush(stdout);

        for (;;) {
            sim_hdr_t h;
            if (recv_all(fd, &h, sizeof h) < 0)
                break;
            if (h.magic != SIM_MAGIC || h.version != SIM_VERSION || h.len > SIM_MAX_PAYLOAD) {
                /* A stream that lost framing cannot be trusted: drop the link. */
                fprintf(stderr, "rover_io: bad header (magic %08x len %u), dropping link\n", h.magic, h.len);
                g_shm->bad_frames++;
                break;
            }
            if (h.len > 0 && recv_all(fd, payload, h.len) < 0)
                break;
            if (handle_frame(&h, payload) != 0) {
                g_shm->bad_frames++;
                fprintf(stderr, "rover_io: rejected frame type %u len %u\n", h.type, h.len);
            }
        }

        pthread_mutex_lock(&g_tx_lock);
        g_client = -1;
        pthread_mutex_unlock(&g_tx_lock);
        close(fd);
        g_shm->link_up = 0;
        printf("rover_io: simulator disconnected\n");
        plog(SLOG2_WARNING, "simulator disconnected");
        fflush(stdout);
    }
    return NULL;
}

static int sender_is_root(int scoid)
{
    struct _client_info info;
    if (ConnectClientInfo(scoid, &info, 0) == -1)
        return 0;
    return info.cred.euid == 0;
}

/* SIM_CMD drives the wheels. By design only motor_rm sends it; the root
 * check below keeps the untrusted AI (non-root uid) out. */
static int allowed_to_sim(uint16_t t)
{
    return t == SIM_CMD || t == SIM_PATH || t == SIM_STATUS || t == SIM_EVENT || t == SIM_MAP;
}

int main(int argc, char **argv)
{
    int prio = PRIO_ROVER_IO, opt;
    while ((opt = getopt(argc, argv, "p:P:D")) != -1) {
        if (opt == 'p') g_port = atoi(optarg);
        else if (opt == 'P') prio = atoi(optarg);
        else if (opt == 'D') g_demo = 1;
        else { fprintf(stderr, "usage: rover_io [-p port] [-P priority] [-D]\n"); return 2; }
    }
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);
    plog_init("rover_io");

    /* Sensor shared memory: others may read it, only we can write it. */
    int fd = shm_open(SENSOR_SHM_NAME, O_RDWR | O_CREAT, 0644);
    if (fd < 0 || ftruncate(fd, sizeof(sensor_shm_t)) < 0) {
        perror("rover_io: shm");
        return 1;
    }
    g_shm = mmap(NULL, sizeof(sensor_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (g_shm == MAP_FAILED) {
        perror("rover_io: mmap");
        return 1;
    }
    close(fd);
    memset(g_shm, 0, sizeof *g_shm);
    g_shm->world_size_m = 64.0f;

    name_attach_t *att = name_attach(NULL, ROVER_IO_NAME, 0);
    if (!att) {
        perror("rover_io: name_attach");
        return 1;
    }

    /* 100 ms heartbeat timer on our own channel. */
    int self = ConnectAttach(0, 0, att->chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent hev;
    SIGEV_PULSE_INIT(&hev, self, prio, PULSE_TIMER, 0);
    timer_t htid;
    struct itimerspec hits = { { 0, 100000000L }, { 0, 100000000L } };
    if (timer_create(CLOCK_MONOTONIC, &hev, &htid) == -1 || timer_settime(htid, 0, &hits, NULL) == -1) {
        perror("rover_io: timer");
        return 1;
    }
    int sup_coid = -1;

    g_start_ns = now_ns();
    pthread_t tid;
    if (pthread_create(&tid, NULL, rx_thread, NULL) != 0) {
        perror("rover_io: pthread_create");
        return 1;
    }
    pthread_t stid;
    pthread_create(&stid, NULL, status_thread, NULL);
    if (g_demo)
        printf("rover_io: demo controls enabled (-D)\n");
    set_prio(prio);

    static union {
        uint16_t type;
        struct _pulse pulse;
        rio_to_sim_t to_sim;
        uint8_t raw[sizeof(rio_to_sim_t) + SIM_MAX_PAYLOAD];
    } msg;

    for (;;) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1) {
            if (errno != EINTR)
                perror("rover_io: MsgReceive");
            continue;
        }
        if (rcvid == 0) {
            if (msg.pulse.code == PULSE_TIMER)
                heartbeat(&sup_coid, PROC_ROVER_IO);
            else if (msg.pulse.code == _PULSE_CODE_DISCONNECT)
                ConnectDetach(msg.pulse.scoid);
            continue;
        }
        if (msg.type == _IO_CONNECT) {
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (msg.type > _IO_BASE && msg.type <= _IO_MAX) {
            MsgError(rcvid, ENOSYS);
            continue;
        }
        if (msg.type != RIO_MSG_TO_SIM || info.msglen < (ssize_t)sizeof(rio_to_sim_t)) {
            MsgError(rcvid, EINVAL);
            continue;
        }
        if (!sender_is_root(info.scoid)) {
            MsgError(rcvid, EPERM);
            continue;
        }
        if (!allowed_to_sim(msg.to_sim.sim_type) || msg.to_sim.len > SIM_MAX_PAYLOAD ||
            info.srcmsglen != (ssize_t)(sizeof(rio_to_sim_t) + msg.to_sim.len)) {
            MsgError(rcvid, EINVAL);
            continue;
        }
        if (msg.to_sim.sim_type == SIM_STATUS)
            status_merge((const char *)msg.raw + sizeof(rio_to_sim_t), msg.to_sim.len);
        int rc = send_frame(msg.to_sim.sim_type, msg.raw + sizeof(rio_to_sim_t), msg.to_sim.len);
        if (rc == 0)
            g_tx_frames++;
        MsgReply(rcvid, rc == 0 ? EOK : ENOTCONN, NULL, 0);
    }
}
