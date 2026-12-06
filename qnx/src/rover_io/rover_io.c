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
 *
 * Usage: rover_io [-p port] [-P priority]
 */
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "prudence_ipc.h"

static sensor_shm_t *g_shm;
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
    if (MsgSendPulse(g_perc_coid, -1, PULSE_SCAN, (int)scan_count) == -1) {
        name_close(g_perc_coid);
        g_perc_coid = -1;
    }
}

/* Validate and publish one frame from the sim. Returns 0 if accepted. */
static int handle_frame(const sim_hdr_t *h, const uint8_t *p)
{
    uint64_t t = now_ns();
    switch (h->type) {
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
        if (s->n > SENSOR_MAX_POINTS || h->len != sizeof(sim_scan_hdr_t) + 12u * s->n)
            return -1;
        uint32_t count;
        seq_write_begin(&g_shm->seq);
        g_shm->scan = *s;
        memcpy(g_shm->pts, p + sizeof(sim_scan_hdr_t), 12u * s->n);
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
    while ((opt = getopt(argc, argv, "p:P:")) != -1) {
        if (opt == 'p') g_port = atoi(optarg);
        else if (opt == 'P') prio = atoi(optarg);
        else { fprintf(stderr, "usage: rover_io [-p port] [-P priority]\n"); return 2; }
    }
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);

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

    pthread_t tid;
    if (pthread_create(&tid, NULL, rx_thread, NULL) != 0) {
        perror("rover_io: pthread_create");
        return 1;
    }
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
        int rc = send_frame(msg.to_sim.sim_type, msg.raw + sizeof(rio_to_sim_t), msg.to_sim.len);
        MsgReply(rcvid, rc == 0 ? EOK : ENOTCONN, NULL, 0);
    }
}
