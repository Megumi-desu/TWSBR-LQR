/*
 * twsbr_logger.c - SD handling ported from Testing-TWSBR/main/sdlog.c
 *
 * File ownership: logger_open() touches the files only while the writer is idle
 * (state CLOSED), then hands them to the writer task (OPEN). logger_close() asks
 * for CLOSING and waits until the writer reports that the files are closed.
 */
#include "twsbr_logger.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "twsbr_config.h"

#define SD_SPI_HOST         SPI3_HOST
#define CLOSE_TIMEOUT_MS    15000
#define PATH_LEN            80
#define EVENT_LINE_LEN      192

typedef enum {
    LS_CLOSED = 0,
    LS_OPEN,
    LS_CLOSING,
} log_state_t;

static const char *TAG = "logger";

static sdmmc_card_t *s_card;
static int s_fd_bin = -1;
static int s_fd_evt = -1;

static atomic_int s_state;
static atomic_bool s_error;
static atomic_uint s_written;
static atomic_uint s_dropped;
static atomic_uint s_ev_dropped;
static atomic_uint s_max_write_us;

static StaticQueue_t s_rec_qbuf;
static uint8_t s_rec_qstore[LOG_QUEUE_LEN * sizeof(twsbr_record_t)];
static QueueHandle_t s_rec_q;

static StaticQueue_t s_ev_qbuf;
static uint8_t s_ev_qstore[LOG_EVENT_QUEUE_LEN * sizeof(logger_event_t)];
static QueueHandle_t s_ev_q;

static StaticSemaphore_t s_closed_buf;
static SemaphoreHandle_t s_closed;

static StaticTask_t s_task_tcb;
static StackType_t s_task_stack[LOG_TASK_STACK];

static twsbr_record_t s_block[LOG_BLOCK_RECORDS];
static uint32_t s_block_n;
static uint32_t s_blocks_since_sync;
static char s_header[TWSBR_HEADER_BYTES];

static bool write_all(int fd, const void *data, size_t len)
{
    const char *p = data;
    size_t done = 0;
    while (done < len) {
        const ssize_t w = write(fd, p + done, len - done);
        if (w <= 0) {
            ESP_LOGE(TAG, "write failed (errno %d)", errno);
            return false;
        }
        done += (size_t)w;
    }
    return true;
}

static void fail(void)
{
    atomic_store(&s_error, true);
}

static void flush_block(void)
{
    if (s_block_n == 0U || atomic_load(&s_error)) {
        s_block_n = 0U;
        return;
    }
    const int64_t t0 = esp_timer_get_time();
    if (!write_all(s_fd_bin, s_block, s_block_n * sizeof(twsbr_record_t))) {
        fail();
    } else {
        (void)atomic_fetch_add(&s_written, s_block_n);
        if (++s_blocks_since_sync >= LOG_FSYNC_BLOCKS) {
            s_blocks_since_sync = 0U;
            if (fsync(s_fd_bin) != 0) {
                ESP_LOGE(TAG, "fsync failed (errno %d)", errno);
                fail();
            }
        }
    }
    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
    if (dt > atomic_load(&s_max_write_us)) {
        atomic_store(&s_max_write_us, dt);
    }
    s_block_n = 0U;
}

static void format_opt(char *out, size_t len, float v)
{
    if (isnan(v)) {
        out[0] = '\0';
    } else {
        (void)snprintf(out, len, "%.6g", (double)v);
    }
}

static void write_events(void)
{
    logger_event_t ev;
    bool wrote = false;
    while (xQueueReceive(s_ev_q, &ev, 0) == pdTRUE) {
        if (atomic_load(&s_error)) {
            continue;
        }
        char cur[24];
        char val[24];
        char line[EVENT_LINE_LEN];
        format_opt(cur, sizeof(cur), ev.current_a);
        format_opt(val, sizeof(val), ev.value);
        const int n = snprintf(line, sizeof(line),
                               "%s,%" PRIu32 ",%" PRIu32 ",%.6f,%.4f,%.4f,%s,%s,%" PRId32 ",%s\n",
                               ev.type, ev.step, ev.k, (double)ev.duty, (double)ev.vs,
                               (double)ev.va, cur, val, ev.n, (ev.note != NULL) ? ev.note : "");
        if (n <= 0 || (size_t)n >= sizeof(line) || !write_all(s_fd_evt, line, (size_t)n)) {
            fail();
        } else {
            wrote = true;
        }
    }
    if (wrote && !atomic_load(&s_error) && fsync(s_fd_evt) != 0) {
        ESP_LOGE(TAG, "event fsync failed (errno %d)", errno);
        fail();
    }
}

static void close_fd(int *fd)
{
    if (*fd < 0) {
        return;
    }
    if (fsync(*fd) != 0) {
        ESP_LOGE(TAG, "fsync on close failed (errno %d)", errno);
        fail();
    }
    if (close(*fd) != 0) {
        ESP_LOGE(TAG, "close failed (errno %d)", errno);
        fail();
    }
    *fd = -1;
}

static void writer_task(void *arg)
{
    (void)arg;
    for (;;) {
        const int state = atomic_load(&s_state);
        if (state == LS_CLOSED) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        twsbr_record_t rec;
        TickType_t wait = (state == LS_OPEN) ? pdMS_TO_TICKS(20) : 0;
        /* Bounded batch so that events are served even while records keep coming */
        for (uint32_t i = 0; i < LOG_BLOCK_RECORDS; i++) {
            if (xQueueReceive(s_rec_q, &rec, wait) != pdTRUE) {
                break;
            }
            wait = 0;
            s_block[s_block_n++] = rec;
            if (s_block_n >= LOG_BLOCK_RECORDS) {
                flush_block();
            }
        }
        write_events();
        if (state == LS_CLOSING && uxQueueMessagesWaiting(s_rec_q) == 0U) {
            flush_block();
            write_events();
            close_fd(&s_fd_bin);
            close_fd(&s_fd_evt);
            atomic_store(&s_state, (int)LS_CLOSED);
            (void)xSemaphoreGive(s_closed);
        }
    }
}

esp_err_t logger_mount(void)
{
    const spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_SD_MOSI,
        .miso_io_num = PIN_SD_MISO,
        .sclk_io_num = PIN_SD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t err = spi_bus_initialize(SD_SPI_HOST, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (err != ESP_OK) {
        return err;
    }
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SD_SPI_HOST;
    host.max_freq_khz = SD_SPI_FREQ_KHZ;

    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.gpio_cs = PIN_SD_CS;
    slot_cfg.host_id = SD_SPI_HOST;

    const esp_vfs_fat_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,    /* never format the user's card */
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };
    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &s_card);
    if (err != ESP_OK) {
        (void)spi_bus_free(SD_SPI_HOST);
        return err;
    }

    atomic_store(&s_state, (int)LS_CLOSED);
    s_rec_q = xQueueCreateStatic(LOG_QUEUE_LEN, sizeof(twsbr_record_t), s_rec_qstore, &s_rec_qbuf);
    s_ev_q = xQueueCreateStatic(LOG_EVENT_QUEUE_LEN, sizeof(logger_event_t), s_ev_qstore, &s_ev_qbuf);
    s_closed = xSemaphoreCreateBinaryStatic(&s_closed_buf);
    (void)xTaskCreateStaticPinnedToCore(writer_task, "log", LOG_TASK_STACK, NULL, LOG_TASK_PRIO,
                                        s_task_stack, &s_task_tcb, LOG_TASK_CORE);
    return ESP_OK;
}

static bool build_header(const char *file, const char *body)
{
    memset(s_header, '\n', sizeof(s_header));
    const int n = snprintf(s_header, sizeof(s_header),
                           "TWSBR %s header_version=%d header_bytes=%u record_bytes=%u\n"
                           "file: %s\n%send_header\n",
                           TWSBR_RECORD_FORMAT, TWSBR_HEADER_VERSION, (unsigned)TWSBR_HEADER_BYTES,
                           (unsigned)sizeof(twsbr_record_t), file, body);
    if (n <= 0 || (size_t)n >= sizeof(s_header)) {
        ESP_LOGE(TAG, "header does not fit in %u bytes", (unsigned)TWSBR_HEADER_BYTES);
        return false;
    }
    s_header[n] = '\n';     /* replace the terminating zero written by snprintf */
    return true;
}

esp_err_t logger_open(const char *stem, const char *header_body, logger_file_t *info)
{
    if (s_rec_q == NULL || atomic_load(&s_state) != LS_CLOSED) {
        return ESP_ERR_INVALID_STATE;
    }
    char bin[PATH_LEN];
    char evt[PATH_LEN];
    int rep = 0;
    for (int n = 1; n < 100; n++) {
        (void)snprintf(bin, sizeof(bin), SD_MOUNT_POINT "/%.32s_r%02d.BIN", stem, n);
        (void)snprintf(evt, sizeof(evt), SD_MOUNT_POINT "/%.32s_r%02d.EVT", stem, n);
        struct stat st;
        if (stat(bin, &st) != 0 && stat(evt, &st) != 0) {
            rep = n;
            break;
        }
    }
    if (rep == 0) {
        ESP_LOGE(TAG, "%s: r01..r99 are all used", stem);
        return ESP_FAIL;
    }
    (void)snprintf(info->stem, sizeof(info->stem), "%.32s_r%02d", stem, rep);

    if (!build_header(info->stem, header_body)) {
        return ESP_ERR_INVALID_SIZE;
    }
    atomic_store(&s_error, false);
    s_fd_bin = open(bin, O_WRONLY | O_CREAT | O_EXCL, 0644);
    s_fd_evt = open(evt, O_WRONLY | O_CREAT | O_EXCL, 0644);
    static const char columns[] = "event,step,k,duty_cmd,vs_v,va_v,current_a,value,n,note\n";
    if (s_fd_bin < 0 || s_fd_evt < 0 ||
        !write_all(s_fd_bin, s_header, sizeof(s_header)) ||
        !write_all(s_fd_evt, columns, sizeof(columns) - 1U) ||
        fsync(s_fd_bin) != 0 || fsync(s_fd_evt) != 0) {
        ESP_LOGE(TAG, "cannot create %s (errno %d)", bin, errno);
        close_fd(&s_fd_bin);
        close_fd(&s_fd_evt);
        fail();
        return ESP_FAIL;
    }

    (void)xQueueReset(s_rec_q);
    (void)xQueueReset(s_ev_q);
    (void)xSemaphoreTake(s_closed, 0);
    s_block_n = 0U;
    s_blocks_since_sync = 0U;
    atomic_store(&s_written, 0U);
    atomic_store(&s_dropped, 0U);
    atomic_store(&s_ev_dropped, 0U);
    atomic_store(&s_max_write_us, 0U);
    atomic_store(&s_state, (int)LS_OPEN);
    return ESP_OK;
}

bool logger_push(const twsbr_record_t *rec)
{
    if (atomic_load(&s_state) != LS_OPEN) {
        return false;
    }
    if (xQueueSend(s_rec_q, rec, 0) != pdTRUE) {
        (void)atomic_fetch_add(&s_dropped, 1U);
        return false;
    }
    return true;
}

bool logger_push_event(const logger_event_t *ev)
{
    if (atomic_load(&s_state) != LS_OPEN) {
        return false;
    }
    if (xQueueSend(s_ev_q, ev, 0) != pdTRUE) {
        (void)atomic_fetch_add(&s_ev_dropped, 1U);
        return false;
    }
    return true;
}

esp_err_t logger_close(void)
{
    if (atomic_load(&s_state) != LS_OPEN) {
        return ESP_ERR_INVALID_STATE;
    }
    atomic_store(&s_state, (int)LS_CLOSING);
    if (xSemaphoreTake(s_closed, pdMS_TO_TICKS(CLOSE_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGE(TAG, "close timed out");
        fail();
        return ESP_ERR_TIMEOUT;
    }
    return (atomic_load(&s_error) || atomic_load(&s_ev_dropped) != 0U) ? ESP_FAIL : ESP_OK;
}

void logger_get_status(logger_status_t *st)
{
    st->open = atomic_load(&s_state) == LS_OPEN;
    st->error = atomic_load(&s_error);
    st->written = atomic_load(&s_written);
    st->dropped = atomic_load(&s_dropped);
    st->ev_dropped = atomic_load(&s_ev_dropped);
    st->max_write_us = atomic_load(&s_max_write_us);
}
