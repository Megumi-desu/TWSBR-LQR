/*
 * twsbr_logger.h - microSD recorder: 80-byte records (.BIN) plus an event file (.EVT)
 *
 * logger_push / logger_push_event: never block, safe in the control task.
 * logger_mount / logger_open / logger_close: block, call from a core 0 task only.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "twsbr_record.h"

typedef struct {
    const char *type;       /* static string, e.g. "step_start" */
    const char *note;       /* static string, may be NULL */
    uint32_t step;
    uint32_t k;
    float duty;             /* duty command, + = forward */
    float vs;               /* [V] */
    float va;               /* [V] */
    float current_a;        /* NAN if not applicable */
    float value;            /* event specific (omega [rad/s], reference volts); NAN if none */
    int32_t n;              /* counts of the tested wheel */
} logger_event_t;

typedef struct {
    char stem[48];          /* file name without directory and extension */
} logger_file_t;

typedef struct {
    bool open;
    bool error;             /* sticky until the next logger_open */
    uint32_t written;       /* records written to the card */
    uint32_t dropped;       /* records lost because the queue was full */
    uint32_t ev_dropped;
    uint32_t max_write_us;  /* longest block write */
} logger_status_t;

/* Mount the card (never formats it) and start the writer task. */
esp_err_t logger_mount(void);

/* Create <stem>_rNN.BIN and .EVT with the first free NN (01..99) and write the header.
 * header_body: "key: value\n" lines. */
esp_err_t logger_open(const char *stem, const char *header_body, logger_file_t *info);

bool logger_push(const twsbr_record_t *rec);
bool logger_push_event(const logger_event_t *ev);

/* Drain the queues, flush, fsync and close. ESP_FAIL if anything was not written. */
esp_err_t logger_close(void);

void logger_get_status(logger_status_t *st);
