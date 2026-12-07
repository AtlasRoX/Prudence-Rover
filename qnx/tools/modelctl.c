/*
 * modelctl: operator command for the AI's model (root only).
 *
 *   modelctl load FILE.pmdl   ask the supervisor to check FILE.pmdl.sig and
 *                             swap the model in (on probation)
 *   modelctl rollback         back to the previous model
 *   modelctl status           which model runs, and how it is doing
 *
 * The supervisor does every check; this only carries the request.
 */
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "prudence_ipc.h"

int main(int argc, char **argv)
{
    sup_model_msg_t m;
    memset(&m, 0, sizeof m);
    m.type = SUP_MSG_MODEL;
    if (argc == 3 && strcmp(argv[1], "load") == 0) {
        m.cmd = MODEL_CMD_LOAD;
        char full[PATH_MAX];
        if (!realpath(argv[2], full)) {
            fprintf(stderr, "modelctl: %s: %s\n", argv[2], strerror(errno));
            return 1;
        }
        if (strlen(full) >= sizeof m.path) {
            fprintf(stderr, "modelctl: path too long\n");
            return 1;
        }
        memcpy(m.path, full, strlen(full) + 1);
    } else if (argc == 2 && strcmp(argv[1], "rollback") == 0) {
        m.cmd = MODEL_CMD_ROLLBACK;
    } else if (argc == 2 && strcmp(argv[1], "status") == 0) {
        m.cmd = MODEL_CMD_STATUS;
    } else {
        fprintf(stderr, "usage: modelctl load FILE.pmdl | rollback | status\n");
        return 2;
    }
    int coid = name_open(SUPERVISOR_NAME, 0);
    if (coid < 0) {
        fprintf(stderr, "modelctl: supervisor not running: %s\n", strerror(errno));
        return 1;
    }
    sup_model_reply_t r;
    if (MsgSend(coid, &m, sizeof m, &r, sizeof r) == -1) {
        fprintf(stderr, "modelctl: %s\n", strerror(errno));
        return 1;
    }
    r.text[sizeof r.text - 1] = 0;
    printf("%s\n", r.text);
    return r.ok ? 0 : 1;
}
