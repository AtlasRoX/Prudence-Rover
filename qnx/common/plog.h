/*
 * System logging through slog2, QNX's structured system logger, in
 * addition to each process's stdout log (/tmp/<name>.log).
 *
 *   slog2info -b supervisor     one process
 *   slog2info -w                follow everything, as it happens
 *
 * Each process registers one buffer set named after itself. Logging never
 * blocks: slog2 writes into a shared-memory ring that slogger2 collects.
 * If registration fails (no slogger2), plog() only prints.
 */
#ifndef PRUDENCE_PLOG_H
#define PRUDENCE_PLOG_H

#include <stdarg.h>
#include <stdio.h>
#include <sys/slog2.h>

static slog2_buffer_t plog_buf;
static int plog_ok;

static inline void plog_init(const char *name)
{
    slog2_buffer_set_config_t cfg = { 0 };
    cfg.num_buffers = 1;
    cfg.buffer_set_name = name;
    cfg.verbosity_level = SLOG2_INFO;
    cfg.buffer_config[0].buffer_name = "events";
    cfg.buffer_config[0].num_pages = 4;
    plog_ok = slog2_register(&cfg, &plog_buf, 0) == 0;
}

/* sev: SLOG2_CRITICAL, SLOG2_ERROR, SLOG2_WARNING, SLOG2_NOTICE, SLOG2_INFO */
static inline void plog(int sev, const char *text)
{
    if (plog_ok)
        slog2c(plog_buf, 0, (uint8_t)sev, text);
}

static inline __attribute__((format(printf, 2, 3), unused)) void plogf(int sev, const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    plog(sev, buf);
}

#endif
