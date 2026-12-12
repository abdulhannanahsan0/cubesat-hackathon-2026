#include "adcs_logger.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "drivers/i2c_sensors.h"
#include "tasks/sd_card_task.h"
#include "obc_time.h"
#include "pus.h"

/*
 * High-rate ADCS logger for the attitude experiments (Tasks 7-10).
 *
 * Paced by an esp_timer (microsecond resolution), not the 10 ms FreeRTOS
 * tick, so 50/100/200 Hz are exact. Each sample is one 46-byte burst of the
 * BNO055 data block, i.e. raw sensors and the chip's own fusion output from
 * the same cycle — exactly the pairing Tasks 8-10 compare.
 *
 *   SD      /sdcard/ADCSnnn.CSV, engineering units (BNO055 default UNIT_SEL:
 *           m/s^2, uT, deg/s, deg), one header line + one row per sample.
 *   console "A,<t_us>,<92 hex chars>" — compact enough for 50 Hz at 115200
 *           baud; tools/adcs_capture.py turns it into the same CSV.
 */

static const char *TAG = "ADCS_LOG";
static TaskHandle_t s_task;
static esp_timer_handle_t s_timer;
static volatile bool s_active;
static uint16_t s_rate;
static uint8_t s_flags;
static int64_t s_end_us;

static int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

static void on_tick(void *arg) {
    xTaskNotifyGive(s_task);                  /* esp_timer callbacks run in the esp_timer task */
}

static FILE *open_next_file(uint16_t *index) {
    char path[32];
    for (uint16_t i = 0; i < 1000; i++) {
        snprintf(path, sizeof(path), "/sdcard/ADCS%03u.CSV", i);
        FILE *probe = fopen(path, "r");
        if (probe) { fclose(probe); continue; }
        *index = i;
        return fopen(path, "w");
    }
    return NULL;
}

bool adcs_logger_start(uint16_t rate_hz, uint16_t duration_s, uint8_t flags) {
    if (rate_hz == 0) { adcs_logger_stop(); return true; }
    if (rate_hz > 200 || duration_s == 0 || duration_s > 1800 || !(flags & 3) || s_active) return false;
    uint8_t probe[BNO055_BLOCK_LEN];
    if (!i2c_sensors_bno_read_block(probe)) {
        ESP_LOGW(TAG, "BNO055 not available — logging refused");
        return false;
    }
    s_rate = rate_hz;
    s_flags = flags;
    s_end_us = esp_timer_get_time() + (int64_t)duration_s * 1000000;
    s_active = true;
    xTaskNotifyGive(s_task);
    esp_timer_start_periodic(s_timer, 1000000 / rate_hz);
    return true;
}

void adcs_logger_stop(void) {
    s_end_us = 0;          /* the task notices, closes the file and reports */
}

static void logger_task(void *arg) {
    uint8_t b[BNO055_BLOCK_LEN];
    char line[256];
    for (;;) {
        while (!s_active) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        FILE *f = NULL;
        uint16_t idx = 0xFFFF;
        sd_status_t sd;
        sd_get_status(&sd);
        if ((s_flags & ADCS_LOG_SD) && sd.mounted && (f = open_next_file(&idx))) {
            uint32_t ts; uint16_t tms;
            obc_time_now(&ts, &tms);
            fprintf(f, "# BNO055 NDOF log, %u Hz, start UTC %lu.%03u, units m/s2 uT dps deg\n"
                       "t_us,acc_x,acc_y,acc_z,mag_x,mag_y,mag_z,gyr_x,gyr_y,gyr_z,"
                       "eul_heading,eul_roll,eul_pitch,qw,qx,qy,qz,lia_x,lia_y,lia_z,"
                       "grv_x,grv_y,grv_z,temp,cal_sys,cal_gyr,cal_acc,cal_mag\n",
                    s_rate, (unsigned long)ts, tms);
        } else if (s_flags & ADCS_LOG_SD) {
            ESP_LOGW(TAG, "SD card not available — %s", (s_flags & ADCS_LOG_CONSOLE) ? "console only" : "nothing to log to");
        }
        ESP_LOGI(TAG, "logging %u Hz to %s%s", s_rate, f ? "SD" : "", (s_flags & ADCS_LOG_CONSOLE) ? " + console" : "");
        pus_event(PUS_SEV_INFO, PUS_EVT_ADCS_LOG_START, s_rate, idx);

        uint32_t n = 0, errors = 0;
        ulTaskNotifyTake(pdTRUE, 0);
        while (esp_timer_get_time() < s_end_us) {
            if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100))) continue;
            int64_t t = esp_timer_get_time();
            if (!i2c_sensors_bno_read_block(b)) { errors++; continue; }
            n++;
            if (f) {
                int len = snprintf(line, sizeof(line),
                    "%lld,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                    "%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%u,%u,%u,%u\n",
                    (long long)t,
                    le16(b + 0) / 100.0, le16(b + 2) / 100.0, le16(b + 4) / 100.0,
                    le16(b + 6) / 16.0, le16(b + 8) / 16.0, le16(b + 10) / 16.0,
                    le16(b + 12) / 16.0, le16(b + 14) / 16.0, le16(b + 16) / 16.0,
                    le16(b + 18) / 16.0, le16(b + 20) / 16.0, le16(b + 22) / 16.0,
                    le16(b + 24) / 16384.0, le16(b + 26) / 16384.0, le16(b + 28) / 16384.0, le16(b + 30) / 16384.0,
                    le16(b + 32) / 100.0, le16(b + 34) / 100.0, le16(b + 36) / 100.0,
                    le16(b + 38) / 100.0, le16(b + 40) / 100.0, le16(b + 42) / 100.0,
                    (int8_t)b[44], b[45] >> 6, (b[45] >> 4) & 3, (b[45] >> 2) & 3, b[45] & 3);
                fwrite(line, 1, len, f);
                if (n % 200 == 0) fflush(f);
            }
            if (s_flags & ADCS_LOG_CONSOLE) {
                char hex[2 * BNO055_BLOCK_LEN + 1];
                for (int i = 0; i < BNO055_BLOCK_LEN; i++) sprintf(hex + 2 * i, "%02X", b[i]);
                printf("A,%lld,%s\n", (long long)t, hex);
            }
        }
        esp_timer_stop(s_timer);
        if (f) fclose(f);
        s_active = false;
        ESP_LOGI(TAG, "stopped: %lu samples, %lu read errors", (unsigned long)n, (unsigned long)errors);
        pus_event(PUS_SEV_INFO, PUS_EVT_ADCS_LOG_STOP, n > 65535 ? 65535 : n, errors > 65535 ? 65535 : errors);
    }
}

void adcs_logger_init(void) {
    xTaskCreatePinnedToCore(logger_task, "adcs_log", 4096, NULL, 6, &s_task, 0);
    const esp_timer_create_args_t a = { .callback = on_tick, .name = "adcs_log" };
    esp_timer_create(&a, &s_timer);
}
