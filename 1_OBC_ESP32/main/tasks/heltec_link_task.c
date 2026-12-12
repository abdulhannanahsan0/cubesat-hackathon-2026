#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/gpio.h"
#include "esp_system.h"
#include "queues.h"
#include "tasks/heltec_link_task.h"
#include "obc_mode.h"
#include "tasks/packetizer_task.h"
#include "tasks/rpi5_link_task.h"
#include "tasks/i2c0_sensors_task.h"
#include "cltu_rx.h"
#include "bench_wifi.h"

#define HELTEC_UART_PORT    UART_NUM_2
/* FIX: the pins silk-screened "TX2 / RX2" on ESP32 dev boards are
 * GPIO17 / GPIO16 — the firmware was configured for GPIO25/26 while the
 * harness was wired to the TX2/RX2 labels, so the OBC->Heltec link was
 * dead and no OBC sensor telemetry ever reached the ground.
 *   ESP32 TX2 (GPIO17)  ->  Heltec GPIO4 (RX)
 *   ESP32 RX2 (GPIO16)  <-  Heltec GPIO5 (TX)   */
#define HELTEC_UART_TX_GPIO 17
#define HELTEC_UART_RX_GPIO 16
#define HELTEC_UART_BAUD    115200

#define BUF_SIZE (1024)

#include "pus.h"
#include "payload_chain.h"
#include "tasks/hk_task.h"
#include "tasks/adcs_logger.h"
#include "obc_time.h"

#include "drivers/i2c_sensors.h"

static const char *TAG = "HELTEC_LINK";

// TC APID and Types
#define TC_APID 0x010
#define TC_TYPE_CMD 1

// TC Commands
#define TC_REBOOT_OBC       0x01
#define TC_SET_TM_RATE      0x03
#define TC_SAFE_MODE        0x04
#define TC_TIME_SYNC        0x07
#define TC_PI5_CONTROL      0x08
#define TC_PING             0x0A
#define TC_REQUEST_TM       0x0B
#define TC_ENABLE_TM        0x0C
/* --- SDR / COMINT payload --- */
#define TC_SDR_SET_FREQ     0x20
#define TC_SDR_SET_RATE     0x21
#define TC_SDR_SET_GAIN     0x22
#define TC_SDR_SCAN         0x23
#define TC_SDR_RECORD       0x24
#define TC_SDR_GET_SPECTRUM 0x25
/* --- power / autonomy --- */
#define TC_SET_MODE         0x30
#define TC_EPS_RAIL         0x31
#define TC_SET_BATT_THRESH  0x32
#define TC_PI_POWER         0x33
/* --- imaging --- */
#define TC_CAM_CAPTURE      0x50
#define TC_THERMAL_CAPTURE  0x51
#define TC_CAM_SET_INTERVAL 0x52
#define TC_CAM_STOP_TIMELAPSE 0x53
/* --- Pi 5 payload, Artas's action vocabulary ----------------------------
   One telecommand per action his command_manager registers. The id space
   0x60..0x74 was free; the action name travels to the payload as text, so
   these ids only have to agree with the ground station's tc_builder. */
#define TC_PL_GET_STATUS      0x60
#define TC_PL_CAPTURE_OPTICAL 0x61
#define TC_PL_RECORD_VIDEO    0x62
#define TC_PL_CAPTURE_THERMAL 0x64
#define TC_PL_START_COMINT    0x65
#define TC_PL_STOP_COMINT     0x66
#define TC_PL_REQUEST_DATA_SVC 0x67
#define TC_PL_CLOSE_DATA_SVC  0x68
#define TC_PL_ENTER_SAFE_MODE 0x69
#define TC_PL_EXIT_SAFE_MODE  0x6A
#define TC_PL_SET_TEMP_THRESH 0x6B
#define TC_PL_START_THERM_MON 0x6C
#define TC_PL_STOP_THERM_MON  0x6D
#define TC_PL_SPECTRUM_SWEEP  0x6E
#define TC_PL_TRIGGER_REC     0x6F
#define TC_PL_CAPTURE_FUSION  0x70
#define TC_PL_RUN_MISSION     0x71
#define TC_PL_ABORT_MISSION   0x72
#define TC_PL_GET_MANIFEST    0x73
#define TC_PL_SHUTDOWN        0x74
#define TC_PL_START_LIVE_COMINT 0x75
#define TC_PL_STOP_LIVE_COMINT  0x76
/* --- data / diagnostics --- */
#define TC_GET_FILE_LIST    0x40
#define TC_DOWNLINK_FILE    0x41
#define TC_SELF_TEST        0x42
#define TC_GET_BOOT_INFO    0x43
#define TC_SENSOR_RESET     0x44
#define TC_TX_ENABLE        0x45
#define TC_MAG_SAMPLE       0x46
/* --- Task 3 payload chain --- */
#define TC_SCHEDULE_IMAGING   0x54
#define TC_SET_CHANNEL_POLICY 0x55
#define TC_ADCS_LOG           0x47   /* u16 rate_hz, u16 duration_s, u8 flags */
#define APID_LINK_CTRL        0x7F0   /* internal OBC->Heltec, never downlinked */

// A simple CRC16 CCITT
static uint16_t crc16_ccitt(const uint8_t *data, size_t size) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < size; i++) {
        crc ^= data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

static volatile uint16_t s_tc_count = 0, s_tx_count = 0;

void heltec_link_counters(uint16_t *tc_count, uint16_t *tx_count)
{
    *tc_count = s_tc_count;
    *tx_count = s_tx_count;
}

static void process_received_packet(const uint8_t *packet, uint16_t total_size) {
    if (total_size < 6) return;
    
    // Parse Primary Header
    uint16_t packet_id = (packet[0] << 8) | packet[1];
    uint16_t apid = packet_id & 0x07FF;
    uint8_t sec_hdr_flag = (packet_id >> 11) & 0x01;
    uint8_t version = (packet_id >> 13) & 0x07;
    
    if (version != 0 || sec_hdr_flag != 1) {
        ESP_LOGE(TAG, "Invalid CCSDS packet format version=%d, sec_hdr=%d", version, sec_hdr_flag);
        return;
    }

    if (apid == TC_APID) {
        // Primary header (6B) + Secondary header (6B) + cmd_id(1B) + CRC(2B)
        if (total_size < PUS_TC_ARG_OFFSET + 2) return;
        /* Verify CRC-16-CCITT before acting — a corrupted frame must never
           trigger a reboot or config change. */
        uint16_t crc_calc = crc16_ccitt(packet, total_size - 2);
        uint16_t crc_recv = ((uint16_t)packet[total_size - 2] << 8) | packet[total_size - 1];
        if (crc_calc != crc_recv) {
            ESP_LOGW(TAG, "TC rejected: CRC mismatch (calc=0x%04X recv=0x%04X)", crc_calc, crc_recv);
            pus_verify(PUS_ST1_ACCEPT_FAIL, 0, PUS_FAIL_CRC);
            pus_event(PUS_SEV_LOW, PUS_EVT_TC_REJECTED, 0, PUS_FAIL_CRC);
            return;
        }
        /* PUS TC: [0..5] primary, [6..10] TC secondary header, args from 11.
           The command id travels in the secondary-header subtype field. */
        if (total_size < PUS_TC_ARG_OFFSET + 2) {
            ESP_LOGW(TAG, "TC rejected: truncated");
            return;
        }
        uint8_t cmd_code = packet[8];                 /* PUS subtype */
        const uint8_t *arg = packet + PUS_TC_ARG_OFFSET;
        uint16_t argc = (uint16_t)(total_size - PUS_TC_ARG_OFFSET - 2);

        ESP_LOGI(TAG, "TC 0x%02X (%u arg bytes)", cmd_code, argc);
        pus_verify(PUS_ST1_ACCEPT_OK, cmd_code, 0);
        s_tc_count++;

        /* PUS service 3 (housekeeping, Task 5) goes to the HK task, which
           reports execution itself. Everything else is service 8 below. */
        if (packet[7] == PUS_SVC_HOUSEKEEPING) {
            hk_task_submit_tc(cmd_code, arg, argc);
            return;
        }

        #define NEED(n) do { if (argc < (n)) { \
            ESP_LOGW(TAG, "TC 0x%02X: needs %d arg bytes, got %u", cmd_code, (n), argc); \
            pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_ILLEGAL_DATA); \
            return; } } while (0)
        #define ARG32(i) (((uint32_t)arg[i]<<24)|((uint32_t)arg[(i)+1]<<16)| \
                          ((uint32_t)arg[(i)+2]<<8)|(uint32_t)arg[(i)+3])
        #define ARG16(i) (((uint16_t)arg[i]<<8)|(uint16_t)arg[(i)+1])

        /* Payload commands are refused outright when the spacecraft is
           safed — that is what the lock-out means. */
        /* These five stay available in every mode: they mirror the payload's
           own SAFE allowlist. Locking out EXIT_SAFE_MODE in particular would
           strand the payload — it refuses to leave safe mode on its own
           authority, so the only way back is a telecommand from here. */
        bool safe_exempt = cmd_code == TC_PL_GET_STATUS      ||
                           cmd_code == TC_PL_ENTER_SAFE_MODE ||
                           cmd_code == TC_PL_EXIT_SAFE_MODE  ||
                           cmd_code == TC_PL_ABORT_MISSION   ||
                           cmd_code == TC_PL_SHUTDOWN;
        bool is_payload_tc = (cmd_code >= 0x20 && cmd_code <= 0x25) ||
                             (cmd_code >= 0x50 && cmd_code <= 0x54) ||
                             (cmd_code >= 0x60 && cmd_code <= 0x76) ||
                              cmd_code == TC_PI5_CONTROL || cmd_code == TC_PI_POWER;
        if (is_payload_tc && !safe_exempt && !obc_mode_payload_allowed()) {
            ESP_LOGW(TAG, "TC 0x%02X refused: payload locked out in %s mode",
                     cmd_code, obc_mode_name(obc_mode_get()));
            pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_UNAVAILABLE);
            return;
        }

        char line[96];
        bool ok = true;

        switch (cmd_code) {
        case TC_REBOOT_OBC:
            pus_verify(PUS_ST1_EXEC_OK, cmd_code, 0);
            pus_event(PUS_SEV_MEDIUM, PUS_EVT_BOOT, 1, 0);
            vTaskDelay(pdMS_TO_TICKS(200));   /* let the report get out first */
            esp_restart();
            break;

        case TC_TIME_SYNC:
            NEED(4);
            packetizer_set_epoch(ARG32(0));
            break;

        case TC_PING:
        case TC_SELF_TEST:
            /* The ground station advertises this as "re-scans the I2C bus",
               and until now it did nothing at all beyond returning an S1 OK.
               Clearing the presence bits makes the sensor task's 10 s retry
               ladder re-probe every device, which is the only re-scan path
               that cannot race the sensor task. */
            i2c_sensors_force_reinit(0x1FF);  /* 0x1FF, not 0xFF: the
                       second IMU lives at bit 8 and would otherwise be
                       skipped by a self test. */
            pus_event(PUS_SEV_INFO, PUS_EVT_SENSOR_RECOVERED, 0, 0);
            break;

        case TC_PI5_CONTROL:
            NEED(1);
            rpi5_send_control(arg[0]);
            break;

        case TC_SAFE_MODE:
        case TC_SET_MODE:
            NEED(1);
            obc_mode_set((obc_mode_t)arg[0]);
            break;

        case TC_SET_BATT_THRESH:
            NEED(4);
            obc_mode_set_batt_thresholds(ARG16(0), ARG16(2));
            break;

        /* ---- Pi 5 payload -------------------------------------------------
           Every one of these is an action name the payload's command_manager
           actually registers, with his parameter keys. The old "SDR,FREQ" /
           "CAM,SHOT" strings were a vocabulary this payload has never
           spoken — it answered them with UNKNOWN_ACTION. */
        case TC_PL_GET_STATUS:
            rpi5_send_action("GET_STATUS", NULL);
            break;
        case TC_PL_CAPTURE_OPTICAL:
            rpi5_send_action("CAPTURE_OPTICAL", NULL);
            pus_event(PUS_SEV_INFO, PUS_EVT_IMAGE_CAPTURED, 0, 0);
            break;
        case TC_PL_RECORD_VIDEO:
            NEED(2);
            snprintf(line, sizeof(line), "dur=%u", ARG16(0));
            rpi5_send_action("RECORD_VIDEO", line);
            break;
        case TC_PL_CAPTURE_THERMAL:
            rpi5_send_action("CAPTURE_THERMAL", NULL);
            pus_event(PUS_SEV_INFO, PUS_EVT_IMAGE_CAPTURED, 1, 0);
            break;
        case TC_PL_CAPTURE_FUSION:
            rpi5_send_action("CAPTURE_FUSION", NULL);
            pus_event(PUS_SEV_INFO, PUS_EVT_IMAGE_CAPTURED, 2, 0);
            break;
        case TC_PL_START_COMINT:
            NEED(4);
            snprintf(line, sizeof(line), "freq=%lu", (unsigned long)ARG32(0));
            rpi5_send_action("START_COMINT", line);
            pus_event(PUS_SEV_INFO, PUS_EVT_SDR_STARTED, ARG16(2), 0);
            break;
        case TC_PL_STOP_COMINT:
            rpi5_send_action("STOP_COMINT", NULL);
            break;
        case TC_PL_START_LIVE_COMINT:
            /* Continuous 12 FPS dual-channel DOA stream. Distinct from
               START_COMINT, which is a single lock-and-report. */
            NEED(4);
            snprintf(line, sizeof(line), "freq=%lu", (unsigned long)ARG32(0));
            rpi5_send_action("START_LIVE_COMINT", line);
            break;
        case TC_PL_STOP_LIVE_COMINT:
            rpi5_send_action("STOP_LIVE_COMINT", NULL);
            break;
        case TC_PL_SPECTRUM_SWEEP:
            NEED(8);
            snprintf(line, sizeof(line), "start_hz=%lu;stop_hz=%lu",
                     (unsigned long)ARG32(0), (unsigned long)ARG32(4));
            rpi5_send_action("START_SPECTRUM_SWEEP", line);
            break;
        case TC_PL_TRIGGER_REC:
            NEED(4);
            snprintf(line, sizeof(line), "freq=%lu", (unsigned long)ARG32(0));
            rpi5_send_action("START_TRIGGER_REC", line);
            break;
        case TC_PL_SET_TEMP_THRESH:
            /* Sent as hundredths of a degree so the uplink stays integer;
               his handler parses threshold_c as a float. */
            NEED(2);
            snprintf(line, sizeof(line), "threshold_c=%d.%02u",
                     (int)((int16_t)ARG16(0) / 100),
                     (unsigned)(abs((int16_t)ARG16(0)) % 100));
            rpi5_send_action("SET_TEMP_THRESH", line);
            break;
        case TC_PL_START_THERM_MON:
            NEED(2);
            snprintf(line, sizeof(line), "interval=%u", ARG16(0));
            rpi5_send_action("START_THERM_MON", line);
            break;
        case TC_PL_STOP_THERM_MON:
            rpi5_send_action("STOP_THERM_MON", NULL);
            break;
        case TC_PL_RUN_MISSION:
            /* Free text: the sequence name arrives as the raw argument. */
            NEED(1);
            snprintf(line, sizeof(line), "seq_id=%.*s", (int)argc, (const char *)arg);
            rpi5_send_action("RUN_MISSION_SEQ", line);
            break;
        case TC_PL_ABORT_MISSION:
            rpi5_send_action("ABORT_MISSION", NULL);
            break;
        case TC_PL_ENTER_SAFE_MODE:
            rpi5_send_action("ENTER_SAFE_MODE", NULL);
            break;
        case TC_PL_EXIT_SAFE_MODE:
            rpi5_send_action("EXIT_SAFE_MODE", NULL);
            break;
        case TC_PL_REQUEST_DATA_SVC:
            rpi5_send_action("REQUEST_DATA_SVC", NULL);
            break;
        case TC_PL_CLOSE_DATA_SVC:
            /* Closes the payload's Wi-Fi server and returns it to low-power
               standby — step 7 of the bulk-download flow. The service is
               meant to be on only while data is actually being pulled. */
            rpi5_send_action("CLOSE_DATA_SVC", NULL);
            break;
        case TC_PL_GET_MANIFEST:
            rpi5_send_action("GET_MANIFEST", NULL);
            break;
        case TC_PL_SHUTDOWN:
            rpi5_send_action("SHUTDOWN", NULL);
            break;

        /* ---- legacy ids, remapped onto the same vocabulary ----------------
           These keep older ground software working. Only the ones with a
           true equivalent are forwarded; the rest are refused explicitly
           rather than sent as an action the payload would reject anyway. */
        case TC_CAM_CAPTURE:
            rpi5_send_action("CAPTURE_OPTICAL", NULL);
            pus_event(PUS_SEV_INFO, PUS_EVT_IMAGE_CAPTURED, 0, 0);
            break;
        case TC_THERMAL_CAPTURE:
            rpi5_send_action("CAPTURE_THERMAL", NULL);
            pus_event(PUS_SEV_INFO, PUS_EVT_IMAGE_CAPTURED, 1, 0);
            break;
        case TC_SDR_SET_FREQ:
            NEED(4);
            snprintf(line, sizeof(line), "freq=%lu", (unsigned long)ARG32(0));
            rpi5_send_action("START_COMINT", line);
            break;
        case TC_SDR_SCAN:
            NEED(10);
            snprintf(line, sizeof(line), "start_hz=%lu;stop_hz=%lu",
                     (unsigned long)ARG32(0), (unsigned long)ARG32(4));
            rpi5_send_action("START_SPECTRUM_SWEEP", line);
            break;
        case TC_SDR_RECORD:
            NEED(2);
            rpi5_send_action("START_TRIGGER_REC", NULL);
            pus_event(PUS_SEV_INFO, PUS_EVT_SDR_STARTED, ARG16(0), 0);
            break;
        case TC_GET_FILE_LIST:
            rpi5_send_action("GET_MANIFEST", NULL);
            break;

        case TC_SDR_SET_RATE:        /* no payload equivalent */
        case TC_SDR_SET_GAIN:
        case TC_SDR_GET_SPECTRUM:
        case TC_CAM_SET_INTERVAL:
        case TC_CAM_STOP_TIMELAPSE:
        case TC_DOWNLINK_FILE:
            ESP_LOGW(TAG, "TC 0x%02X has no equivalent in the payload's "
                     "command set — refused rather than mis-sent", cmd_code);
            pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_UNAVAILABLE);
            ok = false;
            break;

        case TC_PI_POWER:
            NEED(1);
            rpi5_send_control(arg[0] ? 1 : 0);
            break;

        case TC_SENSOR_RESET:
            NEED(1);
            i2c_sensors_force_reinit(arg[0]);
            break;

        case TC_MAG_SAMPLE:
            /* No fusion mode on this BNO055 exposes raw MAG_DATA, so reading
               the field means dropping fusion for ~600 ms. Operator-commanded
               rather than automatic, because it costs attitude continuity. */
            i2c_sensors_request_mag_sample();
            break;

        case TC_GET_BOOT_INFO:
            pus_event(PUS_SEV_INFO, PUS_EVT_BOOT,
                      (uint16_t)esp_reset_reason(),
                      (uint16_t)obc_time_boot_count());
            break;

        case TC_ADCS_LOG:
            NEED(5);
            ok = adcs_logger_start(ARG16(0), ARG16(2), arg[4]);
            if (!ok) pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_ILLEGAL_DATA);
            break;

        case TC_SCHEDULE_IMAGING:
            NEED(5);
            ok = payload_chain_schedule(ARG16(0), arg[2], ARG16(3));
            if (!ok) pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_ILLEGAL_DATA);
            break;

        case TC_SET_CHANNEL_POLICY:
            NEED(1);
            payload_chain_set_policy(arg[0] ? CHANNEL_SHARED : CHANNEL_EXCLUSIVE);
            break;

        case TC_SET_TM_RATE:
            /* <apid u16> <period ms u16>: attitude 0x200 / raw sensors 0x210 */
            NEED(4);
            if (!i2c0_sensors_set_rate(ARG16(0), ARG16(2))) {
                ESP_LOGW(TAG, "SET_TM_RATE apid 0x%03X %u ms not supported (0x200/0x210, 100-10000 ms)",
                         ARG16(0), ARG16(2));
                pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_ILLEGAL_DATA);
                ok = false;
            }
            break;

        case TC_EPS_RAIL:
        case TC_TX_ENABLE:
        case TC_ENABLE_TM:
        case TC_REQUEST_TM:
            /* Handled on the Heltec (radio-side) or awaiting EPS hardware.
               Acknowledged here so the ground still gets verification. */
            ESP_LOGI(TAG, "TC 0x%02X acknowledged (handled downstream)", cmd_code);
            break;

        default:
            ESP_LOGW(TAG, "Unsupported TC 0x%02X", cmd_code);
            pus_verify(PUS_ST1_EXEC_FAIL, cmd_code, PUS_FAIL_ILLEGAL_SUBTYPE);
            pus_event(PUS_SEV_LOW, PUS_EVT_TC_REJECTED, cmd_code, 0);
            ok = false;
            break;
        }
        #undef NEED
        #undef ARG32
        #undef ARG16

        if (ok) pus_verify(PUS_ST1_EXEC_OK, cmd_code, 0);
    } else {
        // Telemetry from Heltec (e.g. GPS)
        ESP_LOGI(TAG, "Received Telemetry, APID: 0x%03X, Size: %d", apid, total_size);
    }
}

/* Diagnostic mirror of the Heltec's own pin scan: find which OBC pin the
 * Heltec's TX is landing on. An idle UART line is DRIVEN HIGH, so a pulldown
 * cannot pull it down (pd == pu). An unconnected pin follows whichever pull
 * is applied (pd != pu). GPIO34-39 are input-only with no internal pulls on
 * the ESP32, so they would read pd == pu always and are excluded; so are the
 * flash pins (6-11), the console (1/3), the SD SPI bus (18/19/23/27) and the
 * Pi link (4/5), which is live and must not be disturbed.
 * Informational only; remove once the harness is settled. */
static void heltec_scan_pins(void)
{
    static const int cand[] = {2, 12, 13, 14, 15, 16, 17, 25, 26, 32, 33};
    ESP_LOGW(TAG, "scanning for an externally driven line (an idle UART sits HIGH)...");
    bool found = false;
    for (unsigned i = 0; i < sizeof(cand) / sizeof(cand[0]); i++) {
        int pin = cand[i];
        gpio_config_t c = {
            .pin_bit_mask = 1ULL << pin,
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        gpio_config(&c);
        vTaskDelay(pdMS_TO_TICKS(4));
        int pd = gpio_get_level(pin);

        c.pull_down_en = GPIO_PULLDOWN_DISABLE;
        c.pull_up_en   = GPIO_PULLUP_ENABLE;
        gpio_config(&c);
        vTaskDelay(pdMS_TO_TICKS(4));
        int pu = gpio_get_level(pin);

        c.pull_up_en = GPIO_PULLUP_DISABLE;
        gpio_config(&c);

        if (pd == pu) {
            found = true;
            ESP_LOGW(TAG, "  GPIO%d: DRIVEN %s  <-- something external is on this pin",
                     pin, pd ? "HIGH" : "LOW");
        }
    }
    if (!found)
        ESP_LOGW(TAG, "  nothing externally driven - the Heltec TX wire is not on "
                      "any scanned OBC pin (is it on 3V3, GND, or a flash pin?)");
    ESP_LOGW(TAG, "scan done.");
}


/* ------------------------------------------------------------------------
 * Payload-chain channel hand-over (Task 3).
 *
 * RUN        normal: every queued TM packet goes straight to the Heltec.
 * PAUSE_REQ  flush what is already queued (it includes the HANDOVER event),
 *            give the Heltec 300 ms to radiate it, then send LINK_CTRL=1.
 * PAUSED     TM keeps being produced and archived; here it is parked in an
 *            onboard ring instead of being radiated.
 * RESUME_REQ send LINK_CTRL=0, then replay the parked packets (oldest
 *            first) at a paced rate ahead of new traffic.
 * The ring drops the OLDEST packet if a hand-over outlasts it (~3 min of
 * nominal TM), so the freshest state always survives.
 * ---------------------------------------------------------------------- */
#define HOLD_RING 192
static lora_tx_item_t s_hold[HOLD_RING];
static uint16_t s_hold_head = 0, s_hold_count = 0, s_hold_dropped = 0;
static uint16_t s_replayed = 0;
static TickType_t s_flush_until = 0;
static uint8_t s_ctrl_seq = 0;


/* =========================================================================
 * BENCH TEST BUILD ONLY (OBC_BENCH_USB_LINK=1, PlatformIO env "bench_usb").
 * NOT FOR FLIGHT. Never set this flag in the flight build.
 *
 * Replaces the whole radio chain (OBC UART2 -> satellite Heltec -> ESP-NOW ->
 * ground Heltec -> laptop) with the OBC's own USB UART, so the laptop ground
 * station talks to the OBC directly, as if it were the satellite in orbit:
 *   downlink  every TM packet that would go to the Heltec is printed as
 *             "RAW_CCSDS:<hex>\n" - exactly the line the ground Heltec prints;
 *   uplink    "TCPKT:<hex>\n" lines from the GS are CRC-checked and handled
 *             like a TC arriving from the satellite Heltec, including the
 *             small part the Heltec itself plays (APID 0x600 ACK, PING echo,
 *             APID 0x500 transceiver HK, NACK of unknown commands).
 * ========================================================================= */
#ifndef OBC_BENCH_USB_LINK
#define OBC_BENCH_USB_LINK 0
#endif
#if OBC_BENCH_USB_LINK
#define BENCH_UART UART_NUM_0
static bool s_bench_tx_on = true;
static uint16_t s_bench_rx = 0, s_bench_seq = 0, s_bench_pus = 0;

static void bench_emit(const uint8_t *d, size_t n)
{
    static const char hx[] = "0123456789ABCDEF";
    char line[12 + 2 * MAX_CCSDS_PACKET_SIZE + 2];
    size_t o = 10;
    memcpy(line, "RAW_CCSDS:", 10);
    for (size_t i = 0; i < n && o + 3 < sizeof(line); i++) { line[o++] = hx[d[i] >> 4]; line[o++] = hx[d[i] & 15]; }
    line[o++] = '\n';
    fwrite(line, 1, o, stdout);              /* one write: never split by another task's log line */
    fflush(stdout);
    bench_wifi_gs_send(line, o);             /* bench_wifi: the ground station on TCP 4000 */
}

/* A packet the satellite Heltec itself would originate (service 3 / 25, like its build_ccsds_packet). */
static void bench_heltec_tm(uint16_t apid, const uint8_t *payload, size_t n)
{
    uint8_t pkt[6 + PUS_TM_SEC_HDR_LEN + 16 + 2];
    uint16_t dl = PUS_TM_SEC_HDR_LEN + n + 2 - 1;
    uint32_t t_s; uint16_t t_ms;
    obc_time_now(&t_s, &t_ms);
    pkt[0] = 0x08 | ((apid >> 8) & 0x07); pkt[1] = apid & 0xFF;
    pkt[2] = 0xC0 | ((s_bench_seq >> 8) & 0x3F); pkt[3] = s_bench_seq & 0xFF;
    s_bench_seq = (s_bench_seq + 1) & 0x3FFF;
    pkt[4] = dl >> 8; pkt[5] = dl & 0xFF;
    uint8_t *q = pus_write_tm_header(pkt + 6, 3, 25, t_s, t_ms);
    pkt[9] = s_bench_pus >> 8; pkt[10] = s_bench_pus & 0xFF; s_bench_pus++;
    memcpy(q, payload, n); q += n;
    uint16_t crc = crc16_ccitt(pkt, q - pkt);
    *q++ = crc >> 8; *q++ = crc & 0xFF;
    if (s_bench_tx_on) bench_emit(pkt, q - pkt);
}

static void bench_ack(uint8_t cmd, uint8_t status, uint16_t echo)
{
    uint8_t p[4] = { cmd, status, (uint8_t)(echo >> 8), (uint8_t)echo };
    bench_heltec_tm(0x600, p, sizeof p);
}

static void bench_hk(void)
{
    /* rssi, snr (none: there is no radio), link tx count, tc rx count, gps state (no GPS on the bench), obc link up */
    uint8_t p[8] = { 0, 0, (uint8_t)(s_tx_count >> 8), (uint8_t)s_tx_count,
                     (uint8_t)(s_bench_rx >> 8), (uint8_t)s_bench_rx, 0, 1 };
    bench_heltec_tm(0x500, p, sizeof p);
}

static bool bench_forwarded(uint8_t id)
{
    static const uint8_t ids[] = { 0x01, 0x03, 0x04, 0x07, 0x08, 0x0B, 0x0C, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25,
        0x30, 0x31, 0x32, 0x33, 0x40, 0x41, 0x42, 0x43, 0x44, 0x46, 0x47, 0x50, 0x51, 0x52, 0x53, 0x54, 0x55,
        0x60, 0x61, 0x62, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x71,
        0x72, 0x73, 0x74, 0x75, 0x76 };
    for (size_t i = 0; i < sizeof ids; i++) if (ids[i] == id) return true;
    return false;
}

/* cubesat_heltec/tc_handler.cpp, with "send to OBC" = run it here. */
static void bench_handle_tc(const uint8_t *p, uint16_t n)
{
    if (n < PUS_TC_ARG_OFFSET + 2) return;
    if (crc16_ccitt(p, n - 2) != (uint16_t)((p[n - 2] << 8) | p[n - 1])) { ESP_LOGW(TAG, "[bench] TC CRC failed"); return; }
    uint16_t apid = ((p[0] & 0x07) << 8) | p[1];
    if (((p[0] >> 4) & 1) != 1 || apid != TC_APID) return;
    s_bench_rx++;
    uint8_t svc = p[7], id = p[8];
    const uint8_t *a = p + PUS_TC_ARG_OFFSET;
    size_t an = n - PUS_TC_ARG_OFFSET - 2;
    ESP_LOGI(TAG, "[bench] TC svc %u cmd 0x%02X, %u arg bytes", svc, id, (unsigned)an);
    if (svc == 3) { process_received_packet(p, n); bench_ack(id, 0, 0); return; }
    switch (id) {
    case 0x0A: if (an >= 2) bench_ack(id, 0, (a[0] << 8) | a[1]); else bench_ack(id, 1, 0); break;   /* PING */
    case 0x09: bench_hk(); bench_ack(id, 0, 0); break;                                               /* REQUEST_HK */
    case 0x02: bench_ack(id, 0, 0); break;                                   /* REBOOT_HELTEC: no Heltec here */
    case 0x05: bench_ack(id, 1, 0); break;                                   /* SET_LORA: retired */
    case 0x06: bench_ack(id, an >= 1 ? 0 : 1, 0); break;                     /* GPS_POWER: GPS lives on the Heltec */
    case 0x45: if (an >= 1) { bench_ack(id, 0, 0); s_bench_tx_on = a[0] != 0; } else bench_ack(id, 1, 0); break;
    default:
        if (bench_forwarded(id)) {
            if (id == 0x07 && an < 4) { bench_ack(id, 1, 0); break; }
            process_received_packet(p, n);
            bench_ack(id, 0, 0);
        } else {
            bench_ack(id, 1, 0);                                             /* NACK_INVALID */
        }
    }
}

static size_t hex_to_bytes(const char *h, uint8_t *out, size_t max)
{
    size_t k = 0;
    for (; h[0] && h[1] && k < max; h += 2) {
        char t[3] = { h[0], h[1], 0 };
        out[k++] = (uint8_t)strtoul(t, NULL, 16);
    }
    return k;
}

/* One line from the ground: a bare PUS TC packet, or (normal case) a CCSDS CLTU that is decoded here
   exactly as the receiver of a real TC link would: BCH correction, de-randomizing, frame checks. */
static void bench_line(const char *line, size_t li)
{
    /* the marker may follow line noise (a port being opened, a half-sent line): look for it, not just at col 0 */
    const char *m;
    if ((m = strstr(line, "TCCLTU:")) || (m = strstr(line, "TCPKT:"))) {
        li -= (size_t)(m - line);
        line = m;
    }
    if (li > 6 && strncmp(line, "TCPKT:", 6) == 0) {
        uint8_t pkt[BUF_SIZE / 4];
        bench_handle_tc(pkt, hex_to_bytes(line + 6, pkt, sizeof pkt));
    } else if (li > 7 && strncmp(line, "TCCLTU:", 7) == 0) {
        uint8_t cl[400], pkt[256];
        size_t cn = hex_to_bytes(line + 7, cl, sizeof cl), pn = 0;
        cltu_info_t inf;
        int r = cltu_decode(cl, cn, pkt, sizeof pkt, &pn, &inf);
        if (r != CLTU_OK) {
            ESP_LOGW(TAG, "[bench] CLTU rejected: %s (%u codeblocks, %u corrected)", cltu_err_name(r),
                     inf.codeblocks, inf.corrected);
            pus_event(PUS_SEV_LOW, PUS_EVT_TC_REJECTED, 0xC000 | r, inf.corrected);
            return;
        }
        ESP_LOGI(TAG, "[bench] CLTU ok: SCID 0x%03X VC %u FSN %u %s, %u codeblocks, %u bit error(s) corrected",
                 inf.scid, inf.vcid, inf.fsn, inf.bypass ? "BD" : "AD", inf.codeblocks, inf.corrected);
        bench_handle_tc(pkt, (uint16_t)pn);
    }
}

/* USB console only (never accepted over the network): "WIFISET:<hex of ssid NUL password>" */
static void bench_usb_admin(const char *line)
{
    const char *m = strstr(line, "WIFISET:");
    if (!m) return;
    uint8_t b[100] = {0};
    size_t n = hex_to_bytes(m + 8, b, sizeof b - 1);
    const char *ssid = (const char *)b;
    size_t sl = strnlen(ssid, n);
    const char *pass = sl < n ? ssid + sl + 1 : "";
    if (sl > 32 || strlen(pass) > 64) { ESP_LOGW(TAG, "WIFISET: name or password too long"); return; }
    bench_wifi_set_network(ssid, pass);
}

static void bench_feed(char *line, size_t *li, const uint8_t *buf, int n, bool usb)
{
    for (int i = 0; i < n; i++) {
        char c = (char)buf[i];
        if (c == '\r') continue;
        if (c != '\n') { if (*li < 599) line[(*li)++] = c; else *li = 0; continue; }
        line[*li] = 0;
        if (usb) bench_usb_admin(line);
        bench_line(line, *li);
        *li = 0;
    }
}

static void bench_rx_poll(void)
{
    static char usb_line[600], net_line[600];
    static size_t usb_li = 0, net_li = 0;
    uint8_t buf[256];
    int n = uart_read_bytes(BENCH_UART, buf, sizeof buf, 0);
    bench_feed(usb_line, &usb_li, buf, n, true);
    while ((n = bench_wifi_gs_recv(buf, sizeof buf)) > 0)
        bench_feed(net_line, &net_li, buf, n, false);
}
#endif /* OBC_BENCH_USB_LINK */

static void send_link_ctrl(uint8_t suspend)
{
    uint8_t pkt[6 + 1 + 2];
    uint16_t len = 1 + 2 - 1;
    pkt[0] = 0x08 | ((APID_LINK_CTRL >> 8) & 0x07);   /* TM, sec hdr flag set */
    pkt[1] = APID_LINK_CTRL & 0xFF;
    pkt[2] = 0xC0 | ((s_ctrl_seq >> 8) & 0x3F);
    pkt[3] = s_ctrl_seq++;
    pkt[4] = len >> 8; pkt[5] = len & 0xFF;
    pkt[6] = suspend;
    uint16_t crc = crc16_ccitt(pkt, 7);
    pkt[7] = crc >> 8; pkt[8] = crc & 0xFF;
#if OBC_BENCH_USB_LINK
    s_bench_tx_on = !suspend;                    /* what the Heltec does with LINK_CTRL */
#else
    uart_write_bytes(HELTEC_UART_PORT, (const char *)pkt, sizeof(pkt));
#endif
    ESP_LOGI(TAG, "LINK_CTRL -> Heltec: %s", suspend ? "SUSPEND downlink" : "RESUME downlink");
}

static void hold_push(const lora_tx_item_t *it)
{
    uint16_t idx = (s_hold_head + s_hold_count) % HOLD_RING;
    if (s_hold_count == HOLD_RING) {             /* full: drop oldest */
        s_hold_head = (s_hold_head + 1) % HOLD_RING;
        s_hold_count--;
        s_hold_dropped++;
        idx = (s_hold_head + s_hold_count) % HOLD_RING;
    }
    s_hold[idx] = *it;
    s_hold_count++;
}

static void tx_to_heltec(const lora_tx_item_t *it)
{
#if OBC_BENCH_USB_LINK
    if (s_bench_tx_on) bench_emit(it->data, it->size);       /* bench: the laptop is the ground station */
#else
    uart_write_bytes(HELTEC_UART_PORT, (const char *)it->data, it->size);
#endif
    s_tx_count++;
}

static void service_tx_gate(void)
{
    lora_tx_item_t it;
    link_gate_t gate = payload_chain_link_gate();

    switch (gate) {
    case LINK_PAUSE_REQ:
        if (s_flush_until == 0) {
            while (xQueueReceive(lora_tx_queue, &it, 0) == pdTRUE)
                tx_to_heltec(&it);
            /* Let the HANDOVER event (queued by pus) reach the packetizer and
               come through here too before the Heltec goes quiet. */
            s_flush_until = xTaskGetTickCount() + pdMS_TO_TICKS(300);
        } else if ((int32_t)(xTaskGetTickCount() - s_flush_until) >= 0) {
            while (xQueueReceive(lora_tx_queue, &it, 0) == pdTRUE)
                tx_to_heltec(&it);
            vTaskDelay(pdMS_TO_TICKS(150));      /* Heltec radiates the tail */
            send_link_ctrl(1);
            s_flush_until = 0;
            s_hold_dropped = 0;
            payload_chain_link_paused();
        } else if (xQueueReceive(lora_tx_queue, &it, pdMS_TO_TICKS(10)) == pdTRUE) {
            tx_to_heltec(&it);
        }
        return;

    case LINK_PAUSED:
        while (xQueueReceive(lora_tx_queue, &it, 0) == pdTRUE) hold_push(&it);
        vTaskDelay(pdMS_TO_TICKS(10));
        return;

    case LINK_RESUME_REQ:
        while (xQueueReceive(lora_tx_queue, &it, 0) == pdTRUE) hold_push(&it);
        send_link_ctrl(0);
        s_replayed = s_hold_count;
        if (s_hold_dropped)
            ESP_LOGW(TAG, "hand-over outlasted the hold ring: %u oldest TM packets dropped",
                     s_hold_dropped);
        payload_chain_link_resumed(s_replayed);
        return;

    case LINK_RUN:
    default:
        break;
    }

    /* Replay parked TM first, paced so the Heltec's 32-deep queue keeps up. */
    if (s_hold_count) {
        it = s_hold[s_hold_head];
        s_hold_head = (s_hold_head + 1) % HOLD_RING;
        s_hold_count--;
        tx_to_heltec(&it);
        vTaskDelay(pdMS_TO_TICKS(15));
        return;
    }
    if (xQueueReceive(lora_tx_queue, &it, 10 / portTICK_PERIOD_MS) == pdTRUE) {
#if !OBC_BENCH_USB_LINK
        ESP_LOGI(TAG, "Sending packet of size %d to Heltec", it.size);
#endif
        tx_to_heltec(&it);
    }
}

void heltec_link_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Starting Heltec UART Link Task");

    uart_config_t uart_config = {
        .baud_rate = HELTEC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    int intr_alloc_flags = 0;

    heltec_scan_pins();   /* before the UART claims 16/17 */

    ESP_ERROR_CHECK(uart_driver_install(HELTEC_UART_PORT, BUF_SIZE * 2, 0, 0, NULL, intr_alloc_flags));
    ESP_ERROR_CHECK(uart_param_config(HELTEC_UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(HELTEC_UART_PORT, HELTEC_UART_TX_GPIO, HELTEC_UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    uint8_t rx_buffer[BUF_SIZE];
    uint16_t rx_idx = 0;

#if OBC_BENCH_USB_LINK
    ESP_ERROR_CHECK(uart_driver_install(BENCH_UART, BUF_SIZE, 0, 0, NULL, 0));
#if OBC_BENCH_WIFI
    bench_wifi_start();
    for (int i = 0; i < 3; i++)
        ESP_LOGW(TAG, "*** BENCH WI-FI BUILD - the GS and the payload laptop connect over Wi-Fi, NOT FOR FLIGHT ***");
#endif
    for (int i = 0; i < 3; i++)
        ESP_LOGW(TAG, "*** BENCH TEST BUILD - USB UART is the space link, NOT FOR FLIGHT ***");
    TickType_t bench_banner = 0, bench_hk_t = 0;
#endif

    while (1) {
#if OBC_BENCH_USB_LINK
        bench_rx_poll();
        if ((int32_t)(xTaskGetTickCount() - bench_banner) >= 0) {
            /* lets the GS auto-detect this port, and says in every log what build this is */
            static const char banner[] = "# GS READY: OBC BENCH USB LINK (test build, not for flight)\n";
            fputs(banner, stdout);
            bench_wifi_gs_send(banner, sizeof banner - 1);
            bench_banner = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
        }
        if ((int32_t)(xTaskGetTickCount() - bench_hk_t) >= 0) {
            bench_hk();                                   /* the Heltec sends its HK every 10 s */
            bench_hk_t = xTaskGetTickCount() + pdMS_TO_TICKS(10000);
        }
#endif
        // 1. Process UART RX
        int len = uart_read_bytes(HELTEC_UART_PORT, rx_buffer + rx_idx, BUF_SIZE - rx_idx, 10 / portTICK_PERIOD_MS);
        if (len > 0) {
            rx_idx += len;
            
            // Try to find a valid packet.
            //
            // The OBC only ever RECEIVES telecommands (APID == TC_APID). Any
            // other APID appearing here is an echo of our own downlink or line
            // noise, NOT an inbound frame — matching on "version==0 &&
            // sec_hdr==1" alone locked onto those echoes and spammed CRC
            // mismatches ("dropping 7 bytes" = a zero-length false header in
            // our own zero-filled telemetry). Require the TC APID and a sane
            // declared length before treating bytes as a packet.
            int search_idx = 0;
            while (search_idx + 6 <= rx_idx) {
                uint16_t packet_id   = (rx_buffer[search_idx] << 8) | rx_buffer[search_idx+1];
                uint16_t apid        = packet_id & 0x07FF;
                uint8_t  version     = (packet_id >> 13) & 0x07;
                uint8_t  sec_hdr_flag = (packet_id >> 11) & 0x01;
                uint16_t data_length = (rx_buffer[search_idx+4] << 8) | rx_buffer[search_idx+5];
                uint16_t total_packet_size = 6 + data_length + 1;

                bool header_plausible =
                    (version == 0) && (sec_hdr_flag == 1) &&
                    (apid == TC_APID) &&                     // only inbound TCs
                    /* 13, not 15. Under PUS a zero-argument telecommand is
                       exactly 6 (primary) + 5 (TC secondary) + 0 + 2 (CRC)
                       bytes. The old 15 was sized for the pre-PUS layout with
                       its cmd_id and args_len bytes, and silently swallowed
                       every command carrying fewer than two argument bytes —
                       SELF_TEST, CAM_CAPTURE, GET_BOOT_INFO and the rest never
                       reached the dispatch at all. */
                    (total_packet_size >= PUS_TC_ARG_OFFSET + 2) &&
                    (total_packet_size <= BUF_SIZE);

                if (header_plausible) {
                    if (search_idx + total_packet_size <= rx_idx) {
                        // We have a full packet
                        uint16_t crc_calc = crc16_ccitt(&rx_buffer[search_idx], total_packet_size - 2);
                        uint16_t crc_rx = (rx_buffer[search_idx + total_packet_size - 2] << 8) | rx_buffer[search_idx + total_packet_size - 1];

                        if (crc_calc == crc_rx) {
                            process_received_packet(&rx_buffer[search_idx], total_packet_size);
                        } else {
                            ESP_LOGW(TAG, "TC CRC mismatch: calc=0x%04X rx=0x%04X, dropping %u bytes",
                                     crc_calc, crc_rx, total_packet_size);
                        }

                        // Shift buffer
                        int remaining = rx_idx - (search_idx + total_packet_size);
                        if (remaining > 0) {
                            memmove(rx_buffer, &rx_buffer[search_idx + total_packet_size], remaining);
                        }
                        rx_idx = remaining;
                        search_idx = 0;
                    } else {
                        // Header looks like a TC but the body hasn't fully
                        // arrived yet — wait for more UART bytes.
                        break;
                    }
                } else {
                    // Not an inbound TC header — slide the window by 1 byte.
                    search_idx++;
                }
            }
            
            if (search_idx > 0 && search_idx < rx_idx) {
                int remaining = rx_idx - search_idx;
                memmove(rx_buffer, &rx_buffer[search_idx], remaining);
                rx_idx = remaining;
            } else if (search_idx >= rx_idx) {
                rx_idx = 0;
            }
        }

        // 2. Process TX Queue, honouring the payload-chain channel gate
        service_tx_gate();
        
        // Feed watchdog if needed
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
