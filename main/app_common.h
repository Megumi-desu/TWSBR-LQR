/*
 * app_common.h - text helpers shared by the applications
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "ctrl_cycle.h"

typedef struct {
    char *buf;
    size_t size;
    size_t len;
    bool overflow;
} text_t;

void text_init(text_t *t, char *buf, size_t size);
void text_add(text_t *t, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* Header keys common to every recording (file name and format line are added by the logger) */
void app_header_common(text_t *t, const platform_info_t *info, const char *record_type,
                       const char *app, float vs_start);

/* Report a fatal start-up error forever. Motors stay disabled. */
void app_halt(const char *msg, esp_err_t err);
