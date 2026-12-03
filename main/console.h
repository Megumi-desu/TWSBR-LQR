/*
 * console.h - UART0 input: stop keys and command lines
 *
 * SPACE or 'x' stops immediately (no Enter), also in the middle of a typed line.
 * Everything else is collected until Enter.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#define CONSOLE_LINE_LEN    48

typedef struct {
    char text[CONSOLE_LINE_LEN];
    uint32_t stop_gen;          /* stop generation when Enter was pressed */
} console_line_t;

esp_err_t console_start(void);
bool console_get_line(console_line_t *line, TickType_t wait);
