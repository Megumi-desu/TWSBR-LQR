/*
 * console.c - see console.h
 */
#include "console.h"

#include <string.h>

#include "ctrl_cycle.h"
#include "driver/uart.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "twsbr_config.h"

#define CONSOLE_UART        UART_NUM_0
#define CONSOLE_RX_BUF      256
#define CONSOLE_QUEUE_LEN   4

static StaticQueue_t s_qbuf;
static uint8_t s_qstore[CONSOLE_QUEUE_LEN * sizeof(console_line_t)];
static QueueHandle_t s_q;
static StaticTask_t s_tcb;
static StackType_t s_stack[KEY_TASK_STACK];

/* Not printf: the key task must never wait for the stdout lock held by another task */
static void echo(const char *s, size_t n)
{
    (void)uart_write_bytes(CONSOLE_UART, s, n);
}

static void key_task(void *arg)
{
    (void)arg;
    console_line_t line = { 0 };
    size_t len = 0;
    for (;;) {
        uint8_t c = 0;
        if (uart_read_bytes(CONSOLE_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == ' ' || c == 'x' || c == 'X') {
            ctrl_cycle_request_stop();      /* first the stop, then the message */
            len = 0;
            echo("\r\n# STOP\r\n", 10);
        } else if (c == '\r' || c == '\n') {
            if (len > 0) {
                line.text[len] = '\0';
                line.stop_gen = ctrl_cycle_stop_generation();
                echo("\r\n", 2);
                if (xQueueSend(s_q, &line, 0) != pdTRUE) {
                    echo("# busy, command dropped\r\n", 25);
                }
                len = 0;
            }
        } else if (c == 0x08 || c == 0x7F) {
            if (len > 0) {
                len--;
                echo("\b \b", 3);
            }
        } else if (c > ' ' && c < 0x7F && len < CONSOLE_LINE_LEN - 1) {
            line.text[len++] = (char)c;
            echo((const char *)&c, 1);
        }
    }
}

esp_err_t console_start(void)
{
    const esp_err_t err = uart_driver_install(CONSOLE_UART, CONSOLE_RX_BUF, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }
    s_q = xQueueCreateStatic(CONSOLE_QUEUE_LEN, sizeof(console_line_t), s_qstore, &s_qbuf);
    (void)xTaskCreateStaticPinnedToCore(key_task, "key", KEY_TASK_STACK, NULL, KEY_TASK_PRIO,
                                        s_stack, &s_tcb, KEY_TASK_CORE);
    return ESP_OK;
}

bool console_get_line(console_line_t *line, TickType_t wait)
{
    return xQueueReceive(s_q, line, wait) == pdTRUE;
}
