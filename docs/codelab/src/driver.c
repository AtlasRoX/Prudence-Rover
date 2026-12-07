/*
 * driver: the trusted controller. Codelab step 3.
 *
 * A 100 Hz loop that no other thread can delay:
 *   - a private channel (_NTO_CHF_PRIVATE): nobody else can send to it;
 *   - a TIMER_PRECISE timer delivers a pulse every 10 ms;
 *   - SCHED_FIFO at a high priority.
 * Each period it writes one command to the motor gate. It measures how late
 * each pulse is. After run_s seconds it goes silent without closing the
 * device, like a hung process, so the gate's dead-man has to act.
 *
 * Build:  qcc -Vgcc_ntox86_64 -o driver driver.c
 * Run:    ./driver 3            (as root, with motor_gate running)
 */
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include "codelab.h"

#define PERIOD_NS 10000000L    /* 10 ms */
#define PRIO      50

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    int run_s = argc > 1 ? atoi(argv[1]) : 3;

    struct sched_param sp = { .sched_priority = PRIO };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    int fd = open(MOTOR_PATH, O_WRONLY);
    if (fd < 0) {
        perror("driver: open " MOTOR_PATH);
        return 1;
    }

    /* Private channel + timer pulse = a periodic wake-up nothing else can touch. */
    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, PRIO, _PULSE_CODE_MINAVAIL, 0);
    timer_t tid;
    struct itimerspec its = { { 0, PERIOD_NS }, { 0, PERIOD_NS } };
    if (chid == -1 || coid == -1 || timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 ||
        timer_settime(tid, TIMER_PRECISE, &its, NULL) == -1) {
        perror("driver: timer");
        return 1;
    }
    printf("driver: 100 Hz at priority %d for %d s\n", PRIO, run_s);

    motor_cmd_t c = { MOTOR_MAGIC, 0, 0.5f };
    uint64_t last = now_ns(), worst = 0;
    int periods = run_s * 100;
    for (int i = 0; i < periods; i++) {
        struct _pulse p;
        if (MsgReceivePulse(chid, &p, sizeof p, NULL) == -1)
            continue;
        uint64_t t = now_ns();
        uint64_t err = t - last > (uint64_t)PERIOD_NS ? t - last - PERIOD_NS : PERIOD_NS - (t - last);
        if (i > 0 && err > worst)
            worst = err;
        last = t;
        c.seq++;
        if (write(fd, &c, sizeof c) != (ssize_t)sizeof c)
            perror("driver: write");
    }
    printf("driver: %d periods, worst period error %llu us\n", periods, (unsigned long long)(worst / 1000));
    printf("driver: now hanging (device still open); the gate must stop the wheels\n");
    sleep(2);
    close(fd);
    return 0;
}
