/*
 * roverwatch: subscribe to the rover's telemetry, /dev/rover/status.
 *
 * Blocks in select() until rover_io says the values changed (ionotify in
 * the resource manager), then prints the keys that changed. No polling,
 * read-only, any user: a science instrument or a ground link can follow the
 * rover this way without any path to its controls.
 *
 *   roverwatch                 every key that changes
 *   roverwatch KEY...          only these keys (e.g. nav model ai_cpu)
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>

#define STATUS_DEV "/dev/rover/status"
#define MAXK 128

static char g_key[MAXK][32], g_val[MAXK][160];
static int g_n;

static int wanted(const char *k, int argc, char **argv)
{
    if (argc < 2)
        return 1;
    for (int i = 1; i < argc; i++)
        if (strcmp(k, argv[i]) == 0)
            return 1;
    return 0;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    int fd = open(STATUS_DEV, O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "roverwatch: %s: %s\n", STATUS_DEV, strerror(errno));
        return 1;
    }
    static char buf[8192];
    unsigned updates = 0;
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (;;) {
        fd_set rf;
        FD_ZERO(&rf);
        FD_SET(fd, &rf);
        struct timeval tv = { 5, 0 };
        int s = select(fd + 1, &rf, NULL, NULL, &tv);
        if (s < 0) {
            if (errno == EINTR) continue;
            perror("roverwatch: select");
            return 1;
        }
        if (s == 0) {
            printf("(no update for 5 s)\n");
            continue;
        }
        lseek(fd, 0, SEEK_SET);
        ssize_t n = read(fd, buf, sizeof buf - 1);
        if (n <= 0) {
            perror("roverwatch: read");
            return 1;
        }
        buf[n] = 0;
        updates++;
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        double el = (double)(t.tv_sec - t0.tv_sec) + (double)(t.tv_nsec - t0.tv_nsec) / 1e9;
        /* Lines are "key<spaces>value"; the first two are a header. */
        char *save = NULL;
        int line = 0;
        for (char *l = strtok_r(buf, "\n", &save); l; l = strtok_r(NULL, "\n", &save), line++) {
            if (line < 2)
                continue;
            char k[32];
            int kl = 0;
            while (l[kl] && l[kl] != ' ' && kl < 31) { k[kl] = l[kl]; kl++; }
            k[kl] = 0;
            const char *v = l + kl;
            while (*v == ' ') v++;
            if (!wanted(k, argc, argv))
                continue;
            int j = 0;
            while (j < g_n && strcmp(g_key[j], k) != 0) j++;
            if (j < g_n && strcmp(g_val[j], v) == 0)
                continue;
            if (j == g_n && g_n < MAXK) g_n++;
            if (j < MAXK) {
                snprintf(g_key[j], sizeof g_key[j], "%s", k);
                snprintf(g_val[j], sizeof g_val[j], "%s", v);
            }
            printf("%8.2f  #%-5u %-17s %s\n", el, updates, k, v);
        }
    }
}
