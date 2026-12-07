/* Shared by the codelab programs: the motor command and its device path. */
#ifndef CODELAB_H
#define CODELAB_H

#include <stdint.h>

#define MOTOR_PATH  "/dev/codelab/motor"
#define MOTOR_MAGIC 0x524F544Du     /* "MOTR" */
#define V_MAX       1.0f            /* m/s */

typedef struct {
    uint32_t magic;
    uint32_t seq;       /* must grow with every command */
    float    v;         /* m/s */
} motor_cmd_t;

#endif
