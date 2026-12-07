/*
 * cpuhog: load the CPUs with busy threads, for stress tests.
 *
 * Usage: cpuhog [-n threads=2] [-p prio=10] [-s fifo|rr|other] [-d seconds=30]
 *
 * With -p below the control loop (50) the rover must not notice. With -p
 * above perception (30) the map goes stale and the rover stops safely.
 */
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static volatile uint64_t g_end_ns;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void *spin(void *arg)
{
    volatile uint64_t x = (uintptr_t)arg;
    while (now_ns() < g_end_ns)
        for (int i = 0; i < 10000; i++)
            x = x * 6364136223846793005ull + 1442695040888963407ull;
    return NULL;
}

int main(int argc, char **argv)
{
    int n = 2, prio = 10, secs = 30, policy = SCHED_RR, opt;
    while ((opt = getopt(argc, argv, "n:p:s:d:")) != -1) {
        if (opt == 'n') n = atoi(optarg);
        else if (opt == 'p') prio = atoi(optarg);
        else if (opt == 'd') secs = atoi(optarg);
        else if (opt == 's') policy = !strcmp(optarg, "fifo") ? SCHED_FIFO : !strcmp(optarg, "other") ? SCHED_OTHER : SCHED_RR;
        else { fprintf(stderr, "usage: cpuhog [-n threads] [-p prio] [-s fifo|rr|other] [-d s]\n"); return 2; }
    }
    if (n < 1 || n > 64) n = 2;
    g_end_ns = now_ns() + (uint64_t)secs * 1000000000ull;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, policy);
    struct sched_param sp = { .sched_priority = prio };
    pthread_attr_setschedparam(&a, &sp);
    pthread_t t[64];
    for (int i = 0; i < n; i++)
        if (pthread_create(&t[i], &a, spin, (void *)(uintptr_t)i) != 0) {
            fprintf(stderr, "cpuhog: cannot start thread %d at priority %d\n", i, prio);
            return 1;
        }
    printf("cpuhog: %d busy threads, priority %d, %s, %d s\n", n, prio,
           policy == SCHED_FIFO ? "fifo" : policy == SCHED_RR ? "rr" : "other", secs);
    fflush(stdout);
    for (int i = 0; i < n; i++)
        pthread_join(t[i], NULL);
    return 0;
}
