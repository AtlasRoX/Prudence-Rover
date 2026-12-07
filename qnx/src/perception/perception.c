/*
 * perception: turns depth scans into the 2.5D elevation map (trusted).
 *
 * Waits on its channel (name_attach "prudence/perception") for:
 *   - PULSE_SCAN from rover_io: copy the newest scan out of /prudence_sensors
 *     (seqlock read), add it to the map, reclassify the touched cells.
 *   - PULSE_TIMER (4 Hz): send a map tile around the rover and a status line
 *     to the sim through rover_io, so the overlay shows what QNX sees.
 *
 * The map lives in /prudence_map (seqlocked). Mode 0644: the untrusted AI
 * can map it read-only but never write it (Z7).
 *
 * Usage: perception [-P priority]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include "prudence_ipc.h"
#include "trav.h"

#define TILE_W 80
#define TILE_H 80
#define TIMER_NS 250000000L

static const sensor_shm_t *g_sens;
static map_shm_t *g_map;
static int g_rio_coid = -1;
static int g_sup_coid = -1;

/* Private copy of the newest scan. */
static sim_scan_hdr_t g_scan;
static sim_point_t g_raw[SENSOR_MAX_POINTS];
static float g_pts[SENSOR_MAX_POINTS][3];
static uint8_t g_mat[SENSOR_MAX_POINTS], g_conf[SENSOR_MAX_POINTS];
static uint32_t g_scan_count, g_reset_count, g_last_scan;
static uint64_t g_scan_rx_ns;
static float g_world_size = 64.0f;

/* Stats for the HUD */
static double g_last_ms, g_max_ms;
static uint32_t g_scans_done, g_scans_missed;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void *map_shm(const char *name, size_t size, int writable)
{
    int fd = shm_open(name, writable ? (O_RDWR | O_CREAT) : O_RDONLY, 0644);
    if (fd < 0)
        return NULL;
    if (writable && ftruncate(fd, (off_t)size) < 0) {
        close(fd);
        return NULL;
    }
    void *p = mmap(NULL, size, writable ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    return p == MAP_FAILED ? NULL : p;
}

/* Copy the newest scan out of shared memory. Returns 0 if it is a new one. */
static int read_scan(void)
{
    for (int tries = 0; tries < 100; tries++) {
        uint32_t v = seq_read_begin(&g_sens->seq);
        uint32_t count = g_sens->scan_count;
        uint32_t resets = g_sens->reset_count;
        float size = g_sens->world_size_m;
        sim_scan_hdr_t hdr = g_sens->scan;
        uint64_t rx = g_sens->scan_rx_ns;
        uint32_t n = hdr.n <= SENSOR_MAX_POINTS ? hdr.n : 0;
        memcpy(g_raw, g_sens->pts, sizeof(sim_point_t) * n);
        if (seq_read_retry(&g_sens->seq, v))
            continue;
        if (count == g_last_scan && resets == g_reset_count)
            return -1;
        g_scan = hdr;
        g_scan.n = n;
        g_scan_rx_ns = rx;
        g_scan_count = count;
        g_world_size = size;
        if (resets != g_reset_count) {
            g_reset_count = resets;
            seq_write_begin(&g_map->seq);
            em_init(&g_map->map, g_world_size);
            g_map->scans = 0;
            g_map->reset_count = resets;
            seq_write_end(&g_map->seq);
            printf("perception: map reset (world %.0f m, cell %.2f m)\n", g_world_size, g_map->map.cell_m);
        }
        if (g_last_scan != 0 && count > g_last_scan + 1)
            g_scans_missed += count - g_last_scan - 1;
        g_last_scan = count;
        return 0;
    }
    return -1; /* writer too busy: try on the next pulse */
}

static void integrate_scan(void)
{
    uint64_t t0 = now_ns();
    em_box_t box;
    seq_write_begin(&g_map->seq);
    for (uint32_t k = 0; k < g_scan.n; k++) {
        g_pts[k][0] = g_raw[k].x;
        g_pts[k][1] = g_raw[k].y;
        g_pts[k][2] = g_raw[k].z;
        g_mat[k] = g_raw[k].terrain;   /* enum sim_terrain == enum em_material */
        g_conf[k] = g_raw[k].conf;
    }
    em_insert_labelled(&g_map->map, &g_pts[0][0], g_mat, g_conf, g_scan.n, &box);
    em_classify(&g_map->map, box);
    g_map->scans++;
    g_map->update_ns = now_ns();
    g_map->scan_rx_ns = g_scan_rx_ns;
    g_map->rover_x = g_scan.x;
    g_map->rover_y = g_scan.y;
    seq_write_end(&g_map->seq);
    g_last_ms = (double)(now_ns() - t0) / 1e6;
    if (g_last_ms > g_max_ms)
        g_max_ms = g_last_ms;
    g_scans_done++;
}

/* Forward one frame to the sim through rover_io. */
static void to_sim(uint16_t sim_type, const void *payload, uint32_t len)
{
    if (g_rio_coid < 0) {
        g_rio_coid = name_open(ROVER_IO_NAME, 0);
        if (g_rio_coid < 0)
            return;
    }
    rio_to_sim_t h = { RIO_MSG_TO_SIM, sim_type, len };
    iov_t iov[2];
    SETIOV(&iov[0], &h, sizeof h);
    SETIOV(&iov[1], (void *)payload, len);
    if (MsgSendv(g_rio_coid, iov, 2, NULL, 0) == -1 && errno != ENOTCONN) {
        name_close(g_rio_coid);
        g_rio_coid = -1;
    }
}

static void send_overlay(void)
{
    static uint8_t buf[sizeof(sim_map_hdr_t) + TILE_W * TILE_H];
    sim_map_hdr_t *h = (sim_map_hdr_t *)buf;
    uint32_t known, obst, steep;

    uint32_t v = seq_read_begin(&g_map->seq); /* we are the only writer: no retry needed */
    (void)v;
    em_tile(&g_map->map, g_map->rover_x, g_map->rover_y, TILE_W, TILE_H,
            buf + sizeof *h, &h->x0, &h->y0);
    /* Show free cells the planner treats with care: risky soil, or a
     * terrain type that is not confidently known. */
    {
        uint8_t *cells = buf + sizeof *h;
        const elevmap_t *m = &g_map->map;
        for (int r = 0; r < TILE_H; r++) {
            for (int c = 0; c < TILE_W; c++) {
                uint8_t *cl = &cells[r * TILE_W + c];
                if (*cl != SIM_MAP_FREE)
                    continue;
                int i = em_index(m, h->x0 + (c + 0.5f) * m->cell_m, h->y0 + (r + 0.5f) * m->cell_m);
                if (i < 0)
                    continue;
                tv_cell_t tc = tv_cell(m, i);
                if (tc.lethal)
                    *cl = SIM_MAP_STEEP;
                else if (tc.conf < TV_CONF_MIN)
                    *cl = SIM_MAP_UNCERTAIN;
                else if (tc.mat == EM_MAT_SAND || tc.mat == EM_MAT_GRAVEL)
                    *cl = SIM_MAP_CAUTION;
            }
        }
    }
    h->cell_m = g_map->map.cell_m;
    h->w = TILE_W;
    h->h = TILE_H;
    em_stats(&g_map->map, &known, &obst, &steep);
    to_sim(SIM_MAP, buf, sizeof buf);

    double age_ms = g_scan_rx_ns ? (double)(now_ns() - g_scan_rx_ns) / 1e6 : -1.0;
    char st[256];
    int n = snprintf(st, sizeof st,
        "perception=%u scans;map_known=%.1f%%;map_obstacle=%u;map_steep=%u;"
        "perc_ms=%.2f (max %.2f);scan_age_ms=%.0f;scans_missed=%u",
        g_scans_done, 100.0 * known / (EM_N * EM_N), obst, steep,
        g_last_ms, g_max_ms, age_ms, g_scans_missed);
    to_sim(SIM_STATUS, st, (uint32_t)n);
}

int main(int argc, char **argv)
{
    int prio = PRIO_PERCEPTION, opt;
    while ((opt = getopt(argc, argv, "P:")) != -1) {
        if (opt == 'P') prio = atoi(optarg);
        else { fprintf(stderr, "usage: perception [-P priority]\n"); return 2; }
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    struct sched_param sp = { .sched_priority = prio };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
        fprintf(stderr, "perception: priority %d: %s\n", prio, strerror(rc));

    while (!(g_sens = map_shm(SENSOR_SHM_NAME, sizeof(sensor_shm_t), 0))) {
        printf("perception: waiting for %s (is rover_io running?)\n", SENSOR_SHM_NAME);
        sleep(1);
    }
    g_map = map_shm(MAP_SHM_NAME, sizeof(map_shm_t), 1);
    if (!g_map) {
        perror("perception: map shm");
        return 1;
    }
    memset(g_map, 0, sizeof *g_map);
    em_init(&g_map->map, g_world_size);
    g_reset_count = 0;

    name_attach_t *att = name_attach(NULL, PERCEPTION_NAME, 0);
    if (!att) {
        perror("perception: name_attach");
        return 1;
    }

    /* Periodic pulse to ourselves for the overlay and status. At our own
     * priority: SIGEV_PULSE_PRIO_INHERIT would deliver it at the priority
     * we were spawned at (the supervisor's), and the thread would go on to
     * integrate scans there, above the control loop. */
    int self = ConnectAttach(0, 0, att->chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self, prio, PULSE_TIMER, 0);
    timer_t tid;
    struct itimerspec its = { { 0, TIMER_NS }, { 0, TIMER_NS } };
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 || timer_settime(tid, 0, &its, NULL) == -1) {
        perror("perception: timer");
        return 1;
    }
    printf("perception: running, map %dx%d cells of %.2f m\n", EM_N, EM_N, g_map->map.cell_m);

    union {
        uint16_t type;
        struct _pulse pulse;
        uint8_t raw[512];
    } msg;

    for (;;) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1) {
            if (errno != EINTR)
                perror("perception: MsgReceive");
            continue;
        }
        if (rcvid == 0) {
            switch (msg.pulse.code) {
            case PULSE_SCAN:
                if (read_scan() == 0)
                    integrate_scan();
                break;
            case PULSE_TIMER:
                send_overlay();
                heartbeat(&g_sup_coid, PROC_PERCEPTION);
                break;
            case _PULSE_CODE_DISCONNECT:
                ConnectDetach(msg.pulse.scoid);
                break;
            }
            continue;
        }
        if (msg.type == _IO_CONNECT)
            MsgReply(rcvid, EOK, NULL, 0);
        else
            MsgError(rcvid, ENOSYS);
    }
}
