#include "sd_card_task.h"
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/gpio.h"
#include "queues.h"

static const char *TAG = "SD_ARCHIVE";

/* CS on GPIO27, not GPIO15. GPIO15 is MTDO, a strapping pin sampled at
   reset — hanging a chip-select off it is a known ESP32 footgun. 27 has no
   strapping role and no boot-time constraint. */
#define SD_CS_GPIO            GPIO_NUM_27

/* SDSPI_HOST_DEFAULT() starts at 20 MHz, which is optimistic over dupont
   jumpers and a common source of intermittent CRC errors. 10 MHz is still
   ~1.2 MB/s — three orders of magnitude more than this archive needs. */
#define SD_MAX_FREQ_KHZ       4000

#define SD_MOUNT_POINT        "/sdcard"
#define SD_SYNC_PERIOD_MS     5000
#define SD_REMOUNT_PERIOD_MS  30000
#define SD_MAX_FILE_BYTES     (4u * 1024 * 1024)
#define SD_MAX_CONSEC_ERRORS  10

static sdmmc_card_t *s_card  = NULL;
static FILE         *s_file  = NULL;
static char          s_path[40];
static bool          s_mounted = false;
static uint32_t      s_packets = 0, s_errors = 0, s_drops = 0;
static uint32_t      s_file_bytes = 0, s_free_mb = 0;
static uint16_t      s_index = 0;
static uint8_t       s_consec_errors = 0;

/* ---------------- Mount / unmount ---------------- */

static void sd_unmount(void)
{
    if (s_file) { fclose(s_file); s_file = NULL; }
    if (s_card) { esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_card); s_card = NULL; }
    s_mounted = false;
    s_consec_errors = 0;
}

static bool sd_mount(void)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,   /* never reformat the mission record */
        .max_files              = 3,
        .allocation_unit_size   = 16 * 1024,
    };

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot          = SPI2_HOST;        /* bus already initialised in app_main */
    host.max_freq_khz  = SD_MAX_FREQ_KHZ;

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = SD_CS_GPIO;
    slot.host_id = SPI2_HOST;

    esp_err_t err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot, &mount_cfg, &s_card);
    if (err != ESP_OK) {
        if (err == ESP_FAIL) {
            ESP_LOGE(TAG, "Card responded but has no FAT filesystem.");
            ESP_LOGE(TAG, "  Format it FAT32 on a PC (<=32GB). Firmware will not reformat.");
        } else {
            ESP_LOGE(TAG, "No response from card (%s). Check, in order:", esp_err_to_name(err));
            ESP_LOGE(TAG, "  1. CS wired to GPIO%d (10k pull-up to 3V3)", SD_CS_GPIO);
            ESP_LOGE(TAG, "  2. VCC — this module has an AMS1117-3.3 LDO and wants 5V.");
            ESP_LOGE(TAG, "     On 3.3V the card sits at ~2.3-2.6V, under its 2.7V minimum.");
            ESP_LOGE(TAG, "     To run off 3.3V, feed the LDO's OUTPUT pad directly.");
            ESP_LOGE(TAG, "  3. GND common with the ESP32");
            ESP_LOGE(TAG, "  4. SCK=18 MOSI=23 MISO=19, card seated");
        }
        s_card = NULL;
        s_mounted = false;
        return false;
    }

    sdmmc_card_print_info(stdout, s_card);
    s_mounted = true;
    return true;
}

/* ---------------- Boot self-test ----------------
   Prove the card actually retains data before trusting it with the mission
   record. An under-volted card mounts happily and then fails here or, worse,
   corrupts silently later. This turns that into a loud boot-time failure. */
static bool sd_selftest(void)
{
    static const char pattern[] = "OBC-SD-SELFTEST-0123456789abcdef";
    char readback[sizeof(pattern)];

    FILE *f = fopen(SD_MOUNT_POINT "/SELFTEST.TXT", "wb");
    if (!f) { ESP_LOGE(TAG, "selftest: cannot create file"); return false; }
    size_t w = fwrite(pattern, 1, sizeof(pattern), f);
    fflush(f);
    fsync(fileno(f));
    fclose(f);
    if (w != sizeof(pattern)) {
        ESP_LOGE(TAG, "selftest: short write (%u/%u bytes)",
                 (unsigned)w, (unsigned)sizeof(pattern));
        return false;
    }

    memset(readback, 0, sizeof(readback));
    f = fopen(SD_MOUNT_POINT "/SELFTEST.TXT", "rb");
    if (!f) { ESP_LOGE(TAG, "selftest: cannot reopen for read"); return false; }
    size_t r = fread(readback, 1, sizeof(readback), f);
    fclose(f);

    if (r != sizeof(pattern) || memcmp(pattern, readback, sizeof(pattern)) != 0) {
        ESP_LOGE(TAG, "selftest: READ-BACK MISMATCH — card is not storing data reliably.");
        ESP_LOGE(TAG, "  Measure VCC at the module during a write: it must be >= 2.7V.");
        return false;
    }

    ESP_LOGI(TAG, "selftest: write/read/verify OK");
    return true;
}

/* ---------------- File rotation ----------------
   One file per boot, capped at SD_MAX_FILE_BYTES, so a single corrupt file
   can never take the whole record with it. */
static bool sd_open_next_file(void)
{
    struct stat st;
    for (uint16_t i = (uint16_t)(s_index + 1); i <= 9999; i++) {
        snprintf(s_path, sizeof(s_path), SD_MOUNT_POINT "/TLM%04u.BIN", (unsigned)i);
        if (stat(s_path, &st) != 0) {          /* free slot */
            s_file = fopen(s_path, "ab");
            if (!s_file) { ESP_LOGE(TAG, "cannot open %s", s_path); return false; }
            s_index      = i;
            s_file_bytes = 0;
            ESP_LOGI(TAG, "archiving to %s", s_path);
            return true;
        }
    }
    ESP_LOGE(TAG, "no free TLMnnnn.BIN slot — card holds 9999 archive files");
    return false;
}

static uint32_t sd_free_mb(void)
{
    uint64_t total = 0, freeb = 0;
    if (esp_vfs_fat_info(SD_MOUNT_POINT, &total, &freeb) != ESP_OK) return 0;
    return (uint32_t)(freeb / (1024u * 1024u));
}

/* ---------------- Public API ---------------- */

void sd_archive_packet(const uint8_t *pkt, size_t len)
{
    if (sd_write_queue == NULL || pkt == NULL || len == 0 || len > MAX_CCSDS_PACKET_SIZE)
        return;

    sd_write_item_t item;
    memcpy(item.data, pkt, len);
    item.size = (uint8_t)len;

    /* Zero timeout, always. A stalled card must never back-pressure the
       packetizer — the LoRa downlink matters more than the archive. */
    if (xQueueSend(sd_write_queue, &item, 0) != pdTRUE)
        s_drops++;
}

void sd_get_status(sd_status_t *out)
{
    if (!out) return;
    out->mounted         = s_mounted;
    out->packets_written = s_packets;
    out->write_errors    = s_errors;
    out->packets_dropped = s_drops;
    out->free_mb         = s_free_mb;   /* cached by the task, no cross-task FS call */
    out->file_index      = s_index;
}

/* ---------------- Task ---------------- */

void sd_card_task(void *pvParameters)
{
    ESP_LOGI(TAG, "SD archive task started (SPI2, CS=GPIO%d, %d kHz).",
             SD_CS_GPIO, SD_MAX_FREQ_KHZ);

    if (sd_mount()) {
        if (sd_selftest() && sd_open_next_file()) {
            s_free_mb = sd_free_mb();
            ESP_LOGI(TAG, "SD archive ready — %lu MB free.", (unsigned long)s_free_mb);
        } else {
            ESP_LOGE(TAG, "SD mounted but failed verification — archive DISABLED.");
            sd_unmount();
        }
    }
    if (!s_mounted) {
        ESP_LOGE(TAG, "No SD archive. Telemetry still downlinks over LoRa and");
        ESP_LOGE(TAG, "still mirrors to the Pi 5. Will retry mount every %d s.",
                 SD_REMOUNT_PERIOD_MS / 1000);
    }

    sd_write_item_t item;
    TickType_t last_sync  = xTaskGetTickCount();
    TickType_t last_mount = xTaskGetTickCount();

    while (1) {
        /* 1 s timeout so the periodic fsync still runs on a quiet link. */
        bool got = (xQueueReceive(sd_write_queue, &item, pdMS_TO_TICKS(1000)) == pdTRUE);
        TickType_t now = xTaskGetTickCount();

        if (!s_mounted) {
            /* Packets are drained and discarded here — the queue must never
               fill and stall the producer just because the card is absent. */
            if ((now - last_mount) > pdMS_TO_TICKS(SD_REMOUNT_PERIOD_MS)) {
                last_mount = now;
                ESP_LOGI(TAG, "retrying SD mount...");
                if (sd_mount()) {
                    if (sd_selftest() && sd_open_next_file()) {
                        s_free_mb = sd_free_mb();
                        ESP_LOGI(TAG, "SD archive recovered — %lu MB free.",
                                 (unsigned long)s_free_mb);
                    } else {
                        sd_unmount();
                    }
                }
            }
            continue;
        }

        if (got && s_file) {
            size_t w = fwrite(item.data, 1, item.size, s_file);
            if (w != item.size) {
                s_errors++;
                s_consec_errors++;
                ESP_LOGE(TAG, "short write (%u/%u) — error %lu",
                         (unsigned)w, item.size, (unsigned long)s_errors);
                if (s_consec_errors >= SD_MAX_CONSEC_ERRORS) {
                    ESP_LOGE(TAG, "%u consecutive write errors — cycling the card",
                             s_consec_errors);
                    sd_unmount();
                    last_mount = now;
                    continue;
                }
            } else {
                s_packets++;
                s_file_bytes += (uint32_t)w;
                s_consec_errors = 0;
            }
        }

        /* Durability flush: a power cut costs at most SD_SYNC_PERIOD_MS of
           telemetry instead of everything since boot. */
        if (s_file && (now - last_sync) > pdMS_TO_TICKS(SD_SYNC_PERIOD_MS)) {
            last_sync = now;
            fflush(s_file);
            fsync(fileno(s_file));
            s_free_mb = sd_free_mb();
        }

        if (s_file && s_file_bytes >= SD_MAX_FILE_BYTES) {
            fflush(s_file);
            fsync(fileno(s_file));
            fclose(s_file);
            s_file = NULL;
            sd_open_next_file();
        }
    }
}
