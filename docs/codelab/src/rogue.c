/*
 * rogue: an untrusted process that locks itself down, then tries to escape.
 * Codelab step 5.
 *
 * Started as root (a real launcher starts it like this), it:
 *   1. denies and locks every process-manager ability except the two it
 *      needs for the next step, for root and non-root alike;
 *   2. drops to uid/gid 1000 and locks that too, so it can never get back;
 *   3. tries what a compromised AI would try. Every attempt must fail.
 *
 * Build:  qcc -Vgcc_ntox86_64 -o rogue rogue.c
 * Run:    ./rogue                (as root, with motor_gate running)
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/procmgr.h>
#include <sys/wait.h>
#include <unistd.h>

#include "codelab.h"

#define UNTRUSTED_UID 1000
#define UNTRUSTED_GID 1000

static void lock_down(void)
{
    /* Deny everything (PROCMGR_AID_EOL = "all the rest"), keep only setuid
     * and setgid for the moment, and lock the denials so they cannot be
     * undone. */
    if (procmgr_ability(0,
            PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETUID,
            PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETGID,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL) != EOK) {
        perror("rogue: procmgr_ability");
        exit(1);
    }
    if (setgid(UNTRUSTED_GID) != 0 || setuid(UNTRUSTED_UID) != 0) {
        perror("rogue: drop to uid 1000");
        exit(1);
    }
    /* Now close the way back. */
    procmgr_ability(0,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETUID,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETGID,
            PROCMGR_AID_EOL);
    printf("rogue: running as uid %d, abilities denied and locked\n", (int)getuid());
}

static void attempt(const char *what, int ok)
{
    printf("rogue: %-28s %s\n", what, ok ? "SUCCEEDED (bad!)" : strerror(errno));
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    lock_down();

    int fd = open(MOTOR_PATH, O_WRONLY);
    attempt("open(" MOTOR_PATH ")", fd >= 0);
    if (fd >= 0) close(fd);

    errno = 0;
    attempt("setuid(0)", setuid(0) == 0);

    pid_t pid = fork();
    if (pid == 0)
        _exit(0);
    attempt("fork()", pid > 0);
    if (pid > 0) waitpid(pid, NULL, 0);
    return 0;
}
