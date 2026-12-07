/*
 * rt_probe: how regular is a periodic real-time loop on this system?
 *
 * Runs the same kind of loop as the verifier's controller (a timer pulse on
 * a private channel, SCHED_FIFO) and records how far each period is from
 * nominal. Prints percentiles of the period error.
 *
 * Usage: rt_probe [-p prio=50] [-r rate_hz=100] [-d seconds=30] [-H] [-q]
 *   -H  ask for a precise (high-resolution) timer: TIMER_PRECISE
 *   -q  one-line output: label p50 p99 p99.9 max over1ms over5ms (us)
 * SIGTERM or SIGINT ends the run early and still prints the results.
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#define MAX_US 100000   /* histogram range: 0..100 ms, 1 us buckets */

static uint32_t hist[MAX_US + 1];
static volatile sig_atomic_t g_stop;

static void on_stop(int sig)
{
    (void)sig;
    g_stop = 1;
}

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static uint32_t pct(uint64_t n, double p)
{
    uint64_t target = (uint64_t)((double)n * p), acc = 0;
    for (uint32_t us = 0; us <= MAX_US; us++) {
        acc += hist[us];
        if (acc > target)
            return us;
    }
    return MAX_US;
}

int main(int argc, char **argv)
{
    int prio = 50, rate = 100, secs = 30, precise = 0, quiet = 0, opt;
    while ((opt = getopt(argc, argv, "p:r:d:Hq")) != -1) {
        if (opt == 'p') prio = atoi(optarg);
        else if (opt == 'r') rate = atoi(optarg);
        else if (opt == 'd') secs = atoi(optarg);
        else if (opt == 'H') precise = 1;
        else if (opt == 'q') quiet = 1;
        else { fprintf(stderr, "usage: rt_probe [-p prio] [-r hz] [-d s] [-H] [-q]\n"); return 2; }
    }
    signal(SIGTERM, on_stop);
    signal(SIGINT, on_stop);
    struct sched_param sp = { .sched_priority = prio };
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) { fprintf(stderr, "rt_probe: priority %d: %s\n", prio, strerror(rc)); return 1; }

    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, prio, _PULSE_CODE_MINAVAIL, 0);
    timer_t tid;
    long period_ns = 1000000000L / rate;
    struct itimerspec its = { { 0, period_ns }, { 0, period_ns } };
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 ||
        timer_settime(tid, precise ? TIMER_PRECISE : 0, &its, NULL) == -1) {
        perror("rt_probe: timer");
        return 1;
    }

    struct _clockperiod cp;
    ClockPeriod(CLOCK_REALTIME, NULL, &cp, 0);
    uint64_t n = 0, last = 0, end = now_ns() + (uint64_t)secs * 1000000000ull;
    uint32_t worst = 0, over1 = 0, over5 = 0;
    struct _pulse pulse;
    while (!g_stop) {
        if (MsgReceivePulse(chid, &pulse, sizeof pulse, NULL) == -1)
            continue;   /* EINTR from SIGTERM: the loop test ends the run */
        uint64_t t = now_ns();
        if (last) {
            int64_t err = (int64_t)(t - last) - period_ns;
            uint32_t us = (uint32_t)((err < 0 ? -err : err) / 1000);
            if (us > worst) worst = us;
            if (us > 1000) over1++;
            if (us > 5000) over5++;
            hist[us > MAX_US ? MAX_US : us]++;
            n++;
        }
        last = t;
        if (t >= end)
            break;
    }
    char label[64];
    snprintf(label, sizeof label, "prio%d-%dHz-%s", prio, rate, precise ? "precise" : "default");
    if (quiet) {
        printf("%s %u %u %u %u %u %u %llu\n", label, pct(n, 0.5), pct(n, 0.99), pct(n, 0.999), worst,
               over1, over5, (unsigned long long)n);
    } else {
        printf("rt_probe %s, %llu periods, clock tick %lu ns\n", label, (unsigned long long)n, (unsigned long)cp.nsec);
        printf("period error (us): p50 %u  p99 %u  p99.9 %u  max %u\n", pct(n, 0.5), pct(n, 0.99), pct(n, 0.999), worst);
        printf("periods off by more than 1 ms: %u, more than 5 ms: %u\n", over1, over5);
    }
    return 0;
}
