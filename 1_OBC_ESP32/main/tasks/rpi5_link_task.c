#include "rpi5_link_task.h"
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "queues.h"
#include "obc_mode.h"
#include "pus.h"
#include "drivers/pi_icd.h"
#include "payload_chain.h"

/*
 * Raspberry Pi 5 payload link — ESP32 UART1 (TX = GPIO4, RX = GPIO5, 115200).
 *
 * Speaks the binary ICD in Artas's sat_payload/comms/protocol_codec.py.
 * The previous homemade "PI,<csv>" / "CTRL,<n>" line protocol is gone: his
 * daemon never spoke it, so the two sides were mutually unintelligible.
 *
 * WIRING (3.3V both sides, no level shifter; common ground mandatory):
 *   ESP32 GPIO4 (TX) -> Pi 5 header pin 10 (GPIO15 / UART0_RXD)
 *   ESP32 GPIO5 (RX) <- Pi 5 header pin 8  (GPIO14 / UART0_TXD)
 *   Pi /boot/firmware/config.txt: dtparam=uart0=on -> /dev/ttyAMA0
 *   (Pins 27/28 are the MLX90640 thermal camera, /dev/ttyAMA1.)
 *
 * PROTOCOL VERSIONING
 *   v1 is the ICD as it shipped; v2 is the revision Artas is implementing
 *   (see ~/Downloads/ICD_CHANGES_FOR_ARTAS.txt). Both payload layouts are
 *   decoded, selected by the PROTO_VER byte in each frame, so the link
 *   keeps working while his side is mid-change and cuts over by itself.
 */

#define PI_UART_PORT   UART_NUM_1

/* bench_wifi test build: the payload laptop is on TCP port 5000 instead of UART1 (same ICD bytes) */
#include "bench_wifi.h"
#if OBC_BENCH_WIFI
#define PI_WRITE(buf, n)       (bench_wifi_pi_send((buf), (n)), (int)(n))
#define PI_READ(buf, n, ticks) bench_wifi_pi_recv((buf), (n), (int)((ticks) * portTICK_PERIOD_MS))
#else
#define PI_WRITE(buf, n)       uart_write_bytes(PI_UART_PORT, (buf), (n))
#define PI_READ(buf, n, ticks) uart_read_bytes(PI_UART_PORT, (buf), (n), (ticks))
#endif
#define PI_TX_GPIO     4
#define PI_RX_GPIO     5
#define PI_BAUD        115200
#define PI_TIMEOUT_MS  8000    /* HEARTBEAT is 2 s; 4 missed = down */

static const char *TAG = "PI5_LINK";

static volatile bool s_uart_ready = false;
static uint16_t s_cmd_seq = 1;
static uint8_t  s_peer_ver = PI_ICD_VER_1;   /* learned from the first frame */

/* Link stats, mirrored into telemetry so the ground can see the payload
   link's health rather than inferring it from missing packets. */
static uint32_t s_frames = 0, s_bad_crc = 0;
static uint32_t s_rx_bytes = 0;   /* raw octets seen on GPIO5 */

/* ---------------- helpers ---------------- */

static void queue_item(telemetry_queue_item_t *item)
{
    if (xQueueSend(telemetry_queue, item, pdMS_TO_TICKS(50)) != pdTRUE)
        ESP_LOGW(TAG, "telemetry queue full — Pi frame dropped");
}

static int16_t sat_i16(float v)
{
    if (v >  327.67f) return  32767;
    if (v < -327.68f) return -32768;
    return (int16_t)(v * 100.0f);
}

/* ---------------- payload decoders ---------------- */

/* pi5_status is the OBC's own one-byte summary for the ground: it is NOT
   Artas's SystemState, which now travels intact in its own field. The two
   enumerations disagree (his 1 is NORMAL, ours is "booting"), so mapping
   one onto the other is done here explicitly rather than by assignment. */
/* Artas's PayloadActivity values that mean the SDR is streaming:
     5 COMINT_SINGLE_LOCK, 6 COMINT_SWEEP, 7 COMINT_TRIGGER,
     10 (0x0A) COMINT_STREAMING — the continuous 12 FPS DOA stream.
   0x0A was added after this check was written and is NOT contiguous with
   5..7 (8 is MISSION_SEQUENCE, 9 is DOWNLINK_ACTIVE), so a range test
   silently reported "SDR off" during live streaming — the one mode where it
   is most obviously on. Enumerate the values rather than assuming a range.
   This is only a fallback: when the payload sends the 21-byte TM_PERIODIC it
   reports sdr_active directly and that value wins. */
static inline uint8_t activity_is_comint(uint8_t activity)
{
    return (activity == 5 || activity == 6 || activity == 7 ||
            activity == 10) ? 1 : 0;
}

static uint8_t derive_pi5_status(uint8_t system_state, uint8_t activity)
{
    switch (system_state) {
        case 0:  return 1;                    /* BOOTING            */
        case 1:  return activity ? 3 : 2;     /* NORMAL: busy / idle */
        case 2:                               /* SAFE_MODE          */
        case 3:  return 3;                    /* FAULT              */
        case 4:  return 0;                    /* SHUTDOWN           */
        default: return 0;
    }
}

/* TM_PERIODIC: v1 ">fffffBB" (22 B), v2 ">hBBBIBBB" (12 B). */
static void on_tm_periodic(const uint8_t *p, uint8_t len, uint8_t ver)
{
    telemetry_queue_item_t item;
    memset(&item, 0, sizeof(item));
    item.type  = TELEM_TYPE_PAYLOAD;
    item.valid = TM_VALID_PI5;

    payload_data_payload_t *d = &item.data.payload;

    if (ver >= PI_ICD_VER_2 && len >= 12) {
        d->cpu_temp          = pi_be_i16(p);
        d->cpu_load_pct      = p[2];
        d->mem_used_pct      = p[3];
        d->storage_used_pct  = p[4];
        d->payload_uptime_s  = pi_be_u32(p + 5);
        d->system_state      = p[9];
        d->payload_activity  = p[10];
        d->battery_ok        = p[11];
        d->pi5_status        = derive_pi5_status(p[9], p[10]);
        d->sdr_active        = activity_is_comint(p[10]);

        /* The payload does not currently transmit SDR tuning state at all, so
           the two fields below stay whatever was last latched from a COMINT
           detection. If it is ever extended to 21 bytes (see
           SDR_TELEMETRY_FOR_ARTAS.txt) this picks the authoritative values up
           automatically, with no version bump — the length gate is enough. */
        if (len >= 21) {
            d->sdr_active           = p[12];
            d->sdr_center_frequency = pi_be_u32(p + 13);
            d->sdr_sample_rate      = pi_be_u32(p + 17);
            item.valid |= TM_VALID_SDR;
        }
    } else if (len >= 22) {
        /* v1 has no storage, uptime or battery field at all — those stay
           zero rather than being invented from the fields it does carry. */
        d->cpu_temp          = sat_i16(pi_be_f32(p + 0));
        d->cpu_load_pct      = (uint8_t)pi_be_f32(p + 4);
        d->mem_used_pct      = (uint8_t)pi_be_f32(p + 8);
        d->system_state      = p[20];
        d->payload_activity  = p[21];
        d->pi5_status        = derive_pi5_status(p[20], p[21]);
        d->sdr_active        = activity_is_comint(p[21]);
    } else {
        ESP_LOGW(TAG, "TM_PERIODIC too short: %u bytes (ver %u)", len, ver);
        return;
    }
    queue_item(&item);
}

/* TM_EVENT: v1 ">fffHHffB" (25 B), v2 ">hhhBBHhB" (13 B). */
static void on_tm_event(const uint8_t *p, uint8_t len, uint8_t ver)
{
    telemetry_queue_item_t item;
    memset(&item, 0, sizeof(item));
    item.type  = TELEM_TYPE_THERMAL_EVT;
    item.valid = TM_VALID_THERMAL;
    thermal_event_payload_t *e = &item.data.thermal_evt;

    if (ver >= PI_ICD_VER_2 && len >= 13) {
        e->max_temp        = pi_be_i16(p + 0);
        e->min_temp        = pi_be_i16(p + 2);
        e->avg_temp        = pi_be_i16(p + 4);
        e->hotspot_x       = p[6];
        e->hotspot_y       = p[7];
        e->cluster_area_px = pi_be_u16(p + 8);
        e->threshold       = pi_be_i16(p + 10);
        e->auto_saved      = p[12];
    } else if (len >= 25) {
        e->max_temp        = sat_i16(pi_be_f32(p + 0));
        e->min_temp        = sat_i16(pi_be_f32(p + 4));
        e->avg_temp        = sat_i16(pi_be_f32(p + 8));
        e->hotspot_x       = (uint8_t)pi_be_u16(p + 12);
        e->hotspot_y       = (uint8_t)pi_be_u16(p + 14);
        e->cluster_area_px = (uint16_t)pi_be_f32(p + 16);
        e->threshold       = sat_i16(pi_be_f32(p + 20));
        e->auto_saved      = p[24];
    } else {
        ESP_LOGW(TAG, "TM_EVENT too short: %u bytes (ver %u)", len, ver);
        return;
    }

    ESP_LOGW(TAG, "Pi thermal alert: max=%d.%02dC at (%u,%u), %u px",
             e->max_temp / 100, abs(e->max_temp % 100),
             e->hotspot_x, e->hotspot_y, e->cluster_area_px);
    queue_item(&item);
}

/* CMD_ACK: v1 ASCII "status|exec|details", v2 binary [status][exec][details]. */
static void on_cmd_ack(const uint8_t *p, uint8_t len, uint16_t seq, uint8_t ver)
{
    telemetry_queue_item_t item;
    memset(&item, 0, sizeof(item));
    item.type = TELEM_TYPE_PAYLOAD_ACK;
    payload_ack_payload_t *a = &item.data.payload_ack;
    a->seq_num = seq;

    const char *details = "";
    size_t dlen = 0;

    if (ver >= PI_ICD_VER_2 && len >= 2) {
        a->status     = p[0];
        a->exec_state = p[1];
        details = (const char *)(p + 2);
        dlen    = (size_t)(len - 2);
    } else if (len >= 1) {
        /* "0|1|COMMAND_QUEUED" — decimal fields, pipe separated. */
        char tmp[64];
        size_t n = len < sizeof(tmp) - 1 ? len : sizeof(tmp) - 1;
        memcpy(tmp, p, n);
        tmp[n] = '\0';
        int st = 0, ex = 0;
        char *f1 = strchr(tmp, '|');
        char *f2 = f1 ? strchr(f1 + 1, '|') : NULL;
        if (f1) { *f1 = '\0'; st = atoi(tmp); }
        if (f2) { *f2 = '\0'; ex = atoi(f1 + 1); details = f2 + 1; dlen = strlen(details); }
        a->status     = (uint8_t)st;
        a->exec_state = (uint8_t)ex;
        /* details points into tmp; copy before it leaves scope */
        if (dlen > sizeof(a->details)) dlen = sizeof(a->details);
        memcpy(a->details, details, dlen);
        a->details_len = (uint8_t)dlen;
        ESP_LOGI(TAG, "Pi ACK seq=%u status=%u state=%u \"%.*s\"",
                 seq, a->status, a->exec_state, (int)dlen, a->details);
        queue_item(&item);
        return;
    } else {
        return;
    }

    if (dlen > sizeof(a->details)) dlen = sizeof(a->details);
    memcpy(a->details, details, dlen);
    a->details_len = (uint8_t)dlen;
    ESP_LOGI(TAG, "Pi ACK seq=%u status=%u state=%u \"%.*s\"",
             seq, a->status, a->exec_state, (int)dlen, a->details);
    queue_item(&item);
}

/* TM_COMINT: v2 only — ">IhhHBBhB" (15 B). Not transmitted by v1 at all. */
static void on_tm_comint(const uint8_t *p, uint8_t len)
{
    if (len < 15) { ESP_LOGW(TAG, "TM_COMINT too short: %u", len); return; }

    telemetry_queue_item_t item;
    memset(&item, 0, sizeof(item));
    item.type = TELEM_TYPE_COMINT;
    comint_payload_t *c = &item.data.comint;

    c->carrier_khz    = pi_be_u32(p + 0);
    c->rel_power_db   = pi_be_i16(p + 4);
    c->snr_db         = pi_be_i16(p + 6);
    c->bw_khz         = pi_be_u16(p + 8);
    c->mod_class_id   = p[10];
    c->confidence_pct = p[11];
    c->doa_bearing    = pi_be_i16(p + 12);
    c->doa_valid      = p[14];

    ESP_LOGI(TAG, "COMINT: %lu kHz SNR %d.%d dB class %u (%u%%) bearing %d.%d deg%s",
             (unsigned long)c->carrier_khz, c->snr_db / 10, abs(c->snr_db % 10),
             c->mod_class_id, c->confidence_pct,
             c->doa_bearing / 10, abs(c->doa_bearing % 10),
             c->doa_valid ? "" : " (DOA invalid)");
    queue_item(&item);

    /* Also latch the tuned frequency into the health snapshot. This is the one
       place the payload leaks a real centre frequency, and APID 0x330 is an
       event — without this the housekeeping packet would report 0 Hz forever
       even while a capture is plainly running. Flagged TM_VALID_SDR so the
       packetizer keeps it across the next TM_PERIODIC. */
    telemetry_queue_item_t sdr;
    memset(&sdr, 0, sizeof(sdr));
    sdr.type  = TELEM_TYPE_PAYLOAD;
    sdr.valid = TM_VALID_SDR;
    sdr.data.payload.sdr_center_frequency = c->carrier_khz * 1000u;
    sdr.data.payload.sdr_active           = 1;
    queue_item(&sdr);
}

/* ---------------- public API ---------------- */

/* Send one CMD_REQUEST. `args` may be NULL; otherwise "k=v;k=v". */
void rpi5_send_action(const char *action, const char *args)
{
    if (!s_uart_ready || action == NULL) {
        ESP_LOGW(TAG, "command dropped — Pi UART not up");
        return;
    }
    uint8_t payload[PI_ICD_MAX_PAYLOAD];
    int n = args && args[0]
          ? snprintf((char *)payload, sizeof(payload), "%s;%s", action, args)
          : snprintf((char *)payload, sizeof(payload), "%s", action);
    if (n <= 0) return;
    if (n > PI_ICD_MAX_PAYLOAD) n = PI_ICD_MAX_PAYLOAD;

    uint8_t frame[PI_ICD_MAX_FRAME];
    size_t flen = pi_icd_encode(frame, sizeof(frame), PI_PKT_CMD_REQUEST,
                                s_cmd_seq, payload, (uint8_t)n, s_peer_ver);
    if (flen == 0) return;

    PI_WRITE( (const char *)frame, flen);
    ESP_LOGI(TAG, "-> Pi seq=%u %.*s", s_cmd_seq, n, (const char *)payload);
    s_cmd_seq++;
}

/* Legacy shim: the telecommand handler still speaks CTRL action numbers.
   Mapped onto Artas's action vocabulary so old TCs keep working. */
void rpi5_send_control(uint8_t action)
{
    static const char *MAP[] = {
        "SHUTDOWN",          /* 0 */
        "GET_STATUS",        /* 1 — power-on needs a MOSFET, not a UART */
        "START_COMINT",      /* 2 */
        "STOP_COMINT",       /* 3 */
        "REBOOT",            /* 4 */
        "CAPTURE_OPTICAL",   /* 5 */
        "CAPTURE_THERMAL",   /* 6 */
    };
    if (action < sizeof(MAP) / sizeof(MAP[0])) rpi5_send_action(MAP[action], NULL);
    else ESP_LOGW(TAG, "unmapped CTRL action %u", action);
}

/* Free-form passthrough for TCs that carry their own argument string. */
void rpi5_send_cmd(const char *line)
{
    if (line == NULL) return;
    /* Old callers pass "CAM,SHOT" style; split on the first comma so the
       action vocabulary stays Artas's. */
    const char *comma = strchr(line, ',');
    if (!comma) { rpi5_send_action(line, NULL); return; }

    char action[32];
    size_t alen = (size_t)(comma - line);
    if (alen >= sizeof(action)) alen = sizeof(action) - 1;
    memcpy(action, line, alen);
    action[alen] = '\0';
    rpi5_send_action(action, comma + 1);
}

/* Mirror a CCSDS packet to the Pi for redundant archiving (ICD item B5).
   The OBC SD card is authoritative; this is the second copy. */
void rpi5_archive_packet(const uint8_t *pkt, size_t len)
{
    if (!s_uart_ready || pkt == NULL || len == 0 || len > 128) return;
    uint8_t frame[PI_ICD_MAX_FRAME];
    size_t flen = pi_icd_encode(frame, sizeof(frame), PI_PKT_TLM_ARCHIVE,
                                0, pkt, (uint8_t)len, s_peer_ver);
    if (flen) PI_WRITE( (const char *)frame, flen);
}

void rpi5_send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (!s_uart_ready) return;
    uint8_t frame[PI_ICD_MAX_FRAME];
    size_t flen = pi_icd_encode(frame, sizeof(frame), (pi_pkt_type_t)type,
                                0, payload, len, s_peer_ver);
    if (flen) PI_WRITE( (const char *)frame, flen);
}

/* ---------------- task ---------------- */

void rpi5_link_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Pi 5 link task started (UART1: TX=GPIO%d RX=GPIO%d @ %d, binary ICD).",
             PI_TX_GPIO, PI_RX_GPIO, PI_BAUD);

    uart_config_t cfg = {
        .baud_rate  = PI_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (!uart_is_driver_installed(PI_UART_PORT)) {
        esp_err_t err = uart_driver_install(PI_UART_PORT, 2048, 2048, 0, NULL, 0);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "UART1 driver install failed: %s — Pi link disabled",
                     esp_err_to_name(err));
            vTaskDelete(NULL);
            return;
        }
    }
    uart_param_config(PI_UART_PORT, &cfg);
    uart_set_pin(PI_UART_PORT, PI_TX_GPIO, PI_RX_GPIO,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    s_uart_ready = true;

    /* A payload lock-out queued at boot (SAFE/SURVIVAL persisted in NVS)
       can only be delivered once the UART exists. */
    obc_mode_deferred_apply();

    pi_icd_rx_t rx;
    pi_icd_rx_reset(&rx);

    uint32_t last_rx_ms = 0;
    uint32_t last_diag_ms = 0;
    bool link_up = false;

    for (;;) {
        uint8_t buf[128];
        int n = PI_READ( buf, sizeof(buf), pdMS_TO_TICKS(100));
        uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
        if (n > 0) s_rx_bytes += (uint32_t)n;

        for (int i = 0; i < n; i++) {
            pi_pkt_type_t type; uint16_t seq; uint8_t ver, plen;
            const uint8_t *pl;
            if (!pi_icd_rx_byte(&rx, buf[i], &type, &seq, &ver, &pl, &plen))
                continue;

            s_frames++;
            last_rx_ms = now_ms;
            if (ver != s_peer_ver) {
                ESP_LOGI(TAG, "Pi ICD version now v%u (was v%u)", ver, s_peer_ver);
                s_peer_ver = ver;
            }
            if (!link_up) {
                ESP_LOGI(TAG, "Pi 5 payload link UP (ICD v%u)", ver);
                link_up = true;
            }

            switch (type) {
                case PI_PKT_TM_PERIODIC: on_tm_periodic(pl, plen, ver);   break;
                case PI_PKT_TM_EVENT:    on_tm_event(pl, plen, ver);      break;
                case PI_PKT_CMD_ACK:     on_cmd_ack(pl, plen, seq, ver);  break;
                case PI_PKT_TM_COMINT:   on_tm_comint(pl, plen);          break;
                case PI_PKT_HEARTBEAT:   /* liveness only */              break;
                case PI_PKT_CHANNEL_REQ:
                    if (plen >= 7)
                        payload_chain_on_channel_request(pl[0], pi_be_u32(pl + 1), pi_be_u16(pl + 5));
                    break;
                case PI_PKT_CHANNEL_RELEASE:
                    if (plen >= 5)
                        payload_chain_on_channel_release(pl[0], pi_be_u32(pl + 1));
                    break;
                default:
                    ESP_LOGW(TAG, "unhandled Pi packet type 0x%02X", (unsigned)type);
                    break;
            }
        }

        if (rx.crc_errors != s_bad_crc) {
            s_bad_crc = rx.crc_errors;
            ESP_LOGW(TAG, "Pi link CRC rejects: %lu (resyncs %lu)",
                     (unsigned long)rx.crc_errors, (unsigned long)rx.resyncs);
        }

        /* Every 10 s, say what the wire is actually doing. Without this the
           task is silent when nothing arrives, which makes "no telemetry"
           indistinguishable from "task never started". The three counters
           separate the three failure modes: no bytes at all is wiring or a
           dead peer; bytes but no frames is a baud or framing mismatch;
           frames with CRC rejects is noise or a codec disagreement. */
        if ((now_ms - last_diag_ms) >= 10000) {
            last_diag_ms = now_ms;
            if (!link_up) {
                ESP_LOGW(TAG, "no payload link — rx %lu bytes, %lu frames, "
                         "%lu CRC rejects since boot (listening on GPIO%d)",
                         (unsigned long)s_rx_bytes, (unsigned long)s_frames,
                         (unsigned long)s_bad_crc, PI_RX_GPIO);
            } else {
                ESP_LOGI(TAG, "payload link up — rx %lu bytes, %lu frames, "
                         "%lu CRC rejects, ICD v%u",
                         (unsigned long)s_rx_bytes, (unsigned long)s_frames,
                         (unsigned long)s_bad_crc, s_peer_ver);
            }
        }

        if (link_up && (now_ms - last_rx_ms) > PI_TIMEOUT_MS) {
            link_up = false;
            ESP_LOGW(TAG, "Pi 5 payload link DOWN (silent %d ms)", PI_TIMEOUT_MS);
            telemetry_queue_item_t item;
            memset(&item, 0, sizeof(item));
            item.type  = TELEM_TYPE_PAYLOAD;
            item.valid = TM_VALID_PI5;      /* zeros: truthfully "no payload" */
            xQueueSend(telemetry_queue, &item, 0);
        }
    }
}
