#include "packetizer_task.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "queues.h"
#include "ccsds_packet.h"
#include "pus.h"
#include "obc_time.h"
#include "obc_mode.h"
#include "i2c0_sensors_task.h"
#include "tasks/rpi5_link_task.h"
#include "tasks/sd_card_task.h"
#include "payload_chain.h"

static const char *TAG = "PACKETIZER";

/* Aggregated last-known telemetry state */
static eps_health_payload_t   local_eps;
static attitude_nav_payload_t local_att;
static payload_data_payload_t local_pay;
static sensor_raw_payload_t   local_raw;
static sun_sensor_payload_t   local_sun;

static uint16_t eps_seq = 0, att_seq = 0, pay_seq = 0, raw_seq = 0;
static uint16_t evt_seq = 0, ver_seq = 0;
static uint16_t thermevt_seq = 0, ack_seq = 0, comint_seq = 0;
static uint16_t hk_seq  = 0;
static uint16_t sun_seq = 0;

/* Consistent copy of the latest state for other tasks (Task 5 HK service).
   Published once per loop under a spinlock so a reader never sees a struct
   half-way through an update. */
static portMUX_TYPE s_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static eps_health_payload_t   s_snap_eps;
static attitude_nav_payload_t s_snap_att;
static payload_data_payload_t s_snap_pay;
static sensor_raw_payload_t   s_snap_raw;

static void publish_snapshot(void) {
    taskENTER_CRITICAL(&s_snap_mux);
    s_snap_eps = local_eps; s_snap_att = local_att;
    s_snap_pay = local_pay; s_snap_raw = local_raw;
    taskEXIT_CRITICAL(&s_snap_mux);
}

void packetizer_get_snapshot(eps_health_payload_t *eps, attitude_nav_payload_t *att,
                             payload_data_payload_t *pay, sensor_raw_payload_t *raw) {
    taskENTER_CRITICAL(&s_snap_mux);
    if (eps) *eps = s_snap_eps;
    if (att) *att = s_snap_att;
    if (pay) *pay = s_snap_pay;
    if (raw) *raw = s_snap_raw;
    taskEXIT_CRITICAL(&s_snap_mux);
}

/* Time now comes from the ESP32 RTC via obc_time, so it survives a reset and
   does not drift with the FreeRTOS tick. Kept as a thin wrapper because
   TC_TIME_SYNC and the Heltec link both call this name. */
void packetizer_set_epoch(uint32_t utc_seconds) {
    obc_time_set_utc(utc_seconds);
}

/* ---- big-endian writers ----------------------------------------------
 * CCSDS is a big-endian standard and the ground decoder reads BE.
 * The old code memcpy'd little-endian ESP32 structs straight into the
 * packet, so every multi-byte field arrived on the ground byte-swapped.
 * All payloads are now serialized explicitly. */
static inline uint8_t *put_u16(uint8_t *p, uint16_t v) {
    *p++ = v >> 8; *p++ = v & 0xFF; return p;
}
static inline uint8_t *put_i16(uint8_t *p, int16_t v)  { return put_u16(p, (uint16_t)v); }
static inline uint8_t *put_u32(uint8_t *p, uint32_t v) {
    *p++ = v >> 24; *p++ = (v >> 16) & 0xFF; *p++ = (v >> 8) & 0xFF; *p++ = v & 0xFF;
    return p;
}
static inline uint8_t *put_i32(uint8_t *p, int32_t v)  { return put_u32(p, (uint32_t)v); }

static size_t serialize_eps(const eps_health_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    p = put_u16(p, s->battery_voltage);
    p = put_i16(p, s->battery_current);
    for (int i = 0; i < 6; i++) p = put_i16(p, s->solar_panel_currents[i]);
    p = put_i16(p, s->obc_temperature);
    *p++ = s->eps_status;
    return (size_t)(p - start);                      /* 19 bytes */
}

static size_t serialize_obc_hk(const obc_hk_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    *p++ = s->sd_mounted;
    p = put_u16(p, s->sd_file_index);
    p = put_u32(p, s->sd_packets_written);
    p = put_u16(p, s->sd_write_errors);
    p = put_u16(p, s->sd_packets_dropped);
    p = put_u16(p, s->sd_free_mb);
    p = put_u32(p, s->obc_uptime_s);
    return (size_t)(p - start);                      /* 17 bytes */
}

/* Quaternion only — 8 bytes, was 21.
   The OBC has no GNSS receiver: the NEO-6M is on the satellite Heltec, which
   builds and downlinks its own APID 0x400. Nothing has ever set TM_VALID_GPS,
   so the 13 GPS bytes that used to ride here were guaranteed zeros — about
   13 bytes/s of LoRa airtime spent transmitting nothing, and a lat/lon of
   0.0/0.0 on the ground that reads as Null Island rather than "no fix".
   The struct keeps its GPS members for now; only the wire is trimmed. */
static size_t serialize_att(const attitude_nav_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    p = put_i16(p, s->quaternion_w);
    p = put_i16(p, s->quaternion_x);
    p = put_i16(p, s->quaternion_y);
    p = put_i16(p, s->quaternion_z);
    return (size_t)(p - start);                      /* 8 bytes */
}

static size_t serialize_pay(const payload_data_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    *p++ = s->pi5_status;
    *p++ = s->cpu_load_pct;
    *p++ = s->mem_used_pct;
    p = put_i16(p, s->cpu_temp);
    p = put_i16(p, s->thermal_cam_min_temp);
    p = put_i16(p, s->thermal_cam_max_temp);
    p = put_i16(p, s->thermal_cam_avg_temp);
    *p++ = s->sdr_active;
    p = put_u32(p, s->sdr_center_frequency);
    p = put_u32(p, s->sdr_sample_rate);
    *p++ = s->storage_used_pct;
    p = put_u32(p, s->payload_uptime_s);
    *p++ = s->system_state;
    *p++ = s->payload_activity;
    *p++ = s->battery_ok;
    return (size_t)(p - start);                      /* 28 bytes */
}

static size_t serialize_sensor_raw(const sensor_raw_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    *p++ = s->present;
    for (int i = 0; i < 3; i++) p = put_i16(p, s->bno_accel[i]);
    for (int i = 0; i < 3; i++) p = put_i16(p, s->bno_gyro[i]);
    for (int i = 0; i < 3; i++) p = put_i16(p, s->bno_mag[i]);
    for (int i = 0; i < 3; i++) p = put_i16(p, s->mpu_accel[i]);
    for (int i = 0; i < 3; i++) p = put_i16(p, s->mpu_gyro[i]);
    for (int i = 0; i < 3; i++) p = put_i16(p, s->mag[i]);
    p = put_i16(p, s->bmp_temp);
    p = put_i32(p, s->bmp_pressure);
    p = put_u16(p, s->bno_mag_age_s);

    /* Identity always goes out (4 bytes) so the ground can name each chip.
       The second IMU's 12-byte block only goes out when one is actually
       fitted, so a single-IMU spacecraft pays nothing for the capability. */
    *p++ = s->imu_addr[0];
    *p++ = s->imu_addr[1];
    *p++ = s->imu_who[0];
    *p++ = s->imu_who[1];
    if (s->imu_addr[1]) {
        for (int i = 0; i < 3; i++) p = put_i16(p, s->imu2_accel[i]);
        for (int i = 0; i < 3; i++) p = put_i16(p, s->imu2_gyro[i]);
    }
    *p++ = s->bno_count;                 /* how many BNO055s were averaged */
    return (size_t)(p - start);          /* 50, or 62 with a second IMU */
}

/* ---- Pi 5 relay payloads ------------------------------------------------
 * Event-driven, not periodic: each arrives on the telemetry queue already
 * decoded from Artas's ICD by rpi5_link_task and goes straight out on its
 * own APID. Field order mirrors the structs in ccsds_packet.h. */
static size_t serialize_thermal_evt(const thermal_event_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    p = put_i16(p, s->max_temp);
    p = put_i16(p, s->min_temp);
    p = put_i16(p, s->avg_temp);
    *p++ = s->hotspot_x;
    *p++ = s->hotspot_y;
    p = put_u16(p, s->cluster_area_px);
    p = put_i16(p, s->threshold);
    *p++ = s->auto_saved;
    return (size_t)(p - start);                      /* 13 bytes */
}

/* Fixed 53 bytes: details[] is zero-padded past details_len so the wire
   format stays constant regardless of the text length. Four of these arrive
   per command, so the ground keys on seq_num and updates in place. */
static size_t serialize_payload_ack(const payload_ack_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    p = put_u16(p, s->seq_num);
    *p++ = s->status;
    *p++ = s->exec_state;
    uint8_t n = (s->details_len > sizeof(s->details))
                    ? (uint8_t)sizeof(s->details) : s->details_len;
    *p++ = n;
    memcpy(p, s->details, n);
    memset(p + n, 0, sizeof(s->details) - n);
    p += sizeof(s->details);
    return (size_t)(p - start);                      /* 53 bytes */
}

static size_t serialize_comint(const comint_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    p = put_u32(p, s->carrier_khz);
    p = put_i16(p, s->rel_power_db);
    p = put_i16(p, s->snr_db);
    p = put_u16(p, s->bw_khz);
    *p++ = s->mod_class_id;
    *p++ = s->confidence_pct;
    p = put_i16(p, s->doa_bearing);
    *p++ = s->doa_valid;
    return (size_t)(p - start);                      /* 15 bytes */
}

/* Map Artas's ExecutionState onto an S1 verification subtype. STARTED and
   RUNNING collapse to EXEC_OK because no progress subtype is defined here —
   the exact state is carried verbatim in the payload either way. */
static uint8_t ack_subtype(uint8_t exec_state, uint8_t status) {
    if (exec_state >= 5) return PUS_ST1_EXEC_FAIL;        /* FAILED, TIMEOUT */
    if (exec_state == 4) return status ? PUS_ST1_EXEC_FAIL : PUS_ST1_EXEC_OK;
    if (exec_state == 1) return status ? PUS_ST1_ACCEPT_FAIL : PUS_ST1_ACCEPT_OK;
    return PUS_ST1_EXEC_OK;                               /* STARTED, RUNNING */
}

static size_t serialize_sun(const sun_sensor_payload_t *s, uint8_t *p) {
    uint8_t *start = p;
    for (int i = 0; i < 4; i++) p = put_u16(p, s->ch_mv[i]);
    p = put_i16(p, s->azimuth);
    p = put_i16(p, s->elevation);
    *p++ = s->flags;
    *p++ = s->i2c_addr;
    return (size_t)(p - start);                      /* 14 bytes */
}

static void send_ccsds_packet(uint16_t apid, uint8_t service, uint8_t subtype,
                              const uint8_t *payload, size_t payload_size,
                              uint16_t *seq_count) {
    uint8_t buffer[MAX_CCSDS_PACKET_SIZE];

    /* SAFE/SURVIVAL suppress the bulky reports outright — this is the
       mode profile actually doing something, not just setting a flag. */
    if (apid != APID_TM_EVENT && apid != APID_TM_VERIFY &&
        !obc_mode_apid_enabled(apid)) return;

    ccsds_primary_header_t pri = {
        .version = 0,
        .type = CCSDS_TYPE_TELEMETRY,
        .sec_hdr_flag = 1,
        .apid = apid,
        .seq_flags = CCSDS_SEQ_STANDALONE,
        .seq_count = *seq_count,
        .data_length = (uint16_t)(PUS_TM_SEC_HDR_LEN + payload_size + 2 - 1)
    };

    uint32_t t_s; uint16_t t_ms;
    obc_time_now(&t_s, &t_ms);

    ccsds_serialize_primary_header(&pri, buffer);
    /* PUS TM secondary header replaces the old bespoke 6-byte one. */
    pus_write_tm_header(buffer + 6, service, subtype, t_s, t_ms);
    memcpy(buffer + 6 + PUS_TM_SEC_HDR_LEN, payload, payload_size);

    size_t crc_offset = 6 + PUS_TM_SEC_HDR_LEN + payload_size;
    uint16_t crc = ccsds_compute_crc(buffer, crc_offset);
    buffer[crc_offset]     = crc >> 8;
    buffer[crc_offset + 1] = crc & 0xFF;
    size_t total = crc_offset + 2;

    *seq_count = (*seq_count + 1) & 0x3FFF;

#if OBC_DEBUG_TELEMETRY
    /* AFTER packetizing: the exact CCSDS bytes leaving the OBC toward the
       Heltec. Compare this against what the ground station prints. */
    {
        char hex[3 * MAX_CCSDS_PACKET_SIZE + 1];
        size_t o = 0;
        for (size_t i = 0; i < total && o + 3 < sizeof(hex); i++)
            o += snprintf(hex + o, sizeof(hex) - o, "%02X ", buffer[i]);
        ESP_LOGI(TAG, "TX  APID 0x%03X seq %u  %u bytes  | %s",
                 apid, (unsigned)((*seq_count - 1) & 0x3FFF), (unsigned)total, hex);
    }
#endif

    lora_tx_item_t lora_item;
    memcpy(lora_item.data, buffer, total);
    lora_item.size = total;
    if (xQueueSend(lora_tx_queue, &lora_item, 0) != pdTRUE) {
        ESP_LOGW(TAG, "LoRa TX queue full — dropped APID 0x%03X", apid);
    }

    /* Dual archive: the OBC SD card is authoritative, the Pi 5 keeps a
       redundant copy. Both calls are non-blocking and drop rather than
       stall — neither archive may ever delay the LoRa downlink. */
    sd_archive_packet(buffer, total);
    rpi5_archive_packet(buffer, total);
}

/* Attitude (0x200) and raw sensors (0x210) follow TC SET_TM_RATE; SAFE / SURVIVAL can only slow them. */
static uint32_t adcs_period_ms(void) {
    uint32_t mode_ms = obc_mode_tm_period_ms(), cmd_ms = i2c0_sensors_period_ms();
    return mode_ms > 1000 ? (cmd_ms > mode_ms ? cmd_ms : mode_ms) : cmd_ms;
}

void packetizer_task(void *pvParameters) {
    ESP_LOGI(TAG, "Central packetizer started (BE serialization).");

    memset(&local_eps, 0, sizeof(local_eps));
    memset(&local_att, 0, sizeof(local_att));
    memset(&local_pay, 0, sizeof(local_pay));
    memset(&local_raw, 0, sizeof(local_raw));
    memset(&local_sun, 0, sizeof(local_sun));

    telemetry_queue_item_t rx;
    uint8_t payload_buf[64];

    TickType_t last_eps = xTaskGetTickCount();
    TickType_t last_hk  = xTaskGetTickCount();
    TickType_t last_att = last_eps;
    TickType_t last_pay = last_eps;
    TickType_t last_raw = last_eps;
    TickType_t last_sun = last_eps;

    while (1) {
        publish_snapshot();
        if (xQueueReceive(telemetry_queue, &rx, pdMS_TO_TICKS(100)) == pdTRUE) {
            switch (rx.type) {
            case TELEM_TYPE_EPS:
                local_eps = rx.data.eps;
                break;

            case TELEM_TYPE_ATTITUDE_NAV:
                /* Merge by explicit validity flags — never by comparing
                   values against zero (qw == 0 is a legal quaternion). */
                if (rx.valid & TM_VALID_IMU) {
                    local_att.quaternion_w = rx.data.att_nav.quaternion_w;
                    local_att.quaternion_x = rx.data.att_nav.quaternion_x;
                    local_att.quaternion_y = rx.data.att_nav.quaternion_y;
                    local_att.quaternion_z = rx.data.att_nav.quaternion_z;
                }
                /* Never taken: no OBC producer sets TM_VALID_GPS, because the
                   GNSS lives on the Heltec and downlinks as APID 0x400. Kept
                   so the merge still works if a GNSS is ever added to I2C0. */
                if (rx.valid & TM_VALID_GPS) {
                    local_att.gps_latitude   = rx.data.att_nav.gps_latitude;
                    local_att.gps_longitude  = rx.data.att_nav.gps_longitude;
                    local_att.gps_altitude   = rx.data.att_nav.gps_altitude;
                    local_att.gps_fix_status = rx.data.att_nav.gps_fix_status;
                }
                payload_chain_note_attitude(&local_att, (rx.valid & TM_VALID_IMU) != 0);
                break;

            case TELEM_TYPE_SENSOR_RAW:
                local_raw = rx.data.sensor_raw;
                payload_chain_note_raw(&local_raw);
                break;

            case TELEM_TYPE_SUN:
                local_sun = rx.data.sun;
                break;

            case TELEM_TYPE_PAYLOAD:
                if (rx.valid & TM_VALID_THERMAL) {
                    local_pay.thermal_cam_min_temp = rx.data.payload.thermal_cam_min_temp;
                    local_pay.thermal_cam_max_temp = rx.data.payload.thermal_cam_max_temp;
                    local_pay.thermal_cam_avg_temp = rx.data.payload.thermal_cam_avg_temp;
                }
                if (rx.valid & TM_VALID_PI5) {
                    /* Health fields only. The SDR tuning pair is deliberately
                       NOT copied here: this item is built from a memset struct
                       every 10 s, so copying it would zero the frequency
                       latched from the last COMINT detection. */
                    local_pay.pi5_status           = rx.data.payload.pi5_status;
                    local_pay.cpu_load_pct         = rx.data.payload.cpu_load_pct;
                    local_pay.mem_used_pct         = rx.data.payload.mem_used_pct;
                    local_pay.cpu_temp             = rx.data.payload.cpu_temp;
                    local_pay.sdr_active           = rx.data.payload.sdr_active;
                    local_pay.storage_used_pct     = rx.data.payload.storage_used_pct;
                    local_pay.payload_uptime_s     = rx.data.payload.payload_uptime_s;
                    local_pay.system_state         = rx.data.payload.system_state;
                    local_pay.payload_activity     = rx.data.payload.payload_activity;
                    local_pay.battery_ok           = rx.data.payload.battery_ok;
                }
                if (rx.valid & TM_VALID_SDR) {
                    local_pay.sdr_active           = rx.data.payload.sdr_active;
                    local_pay.sdr_center_frequency = rx.data.payload.sdr_center_frequency;
                    /* Stays 0 until the payload transmits it — inventing it
                       from his config default would be wrong for every
                       dual-channel DOA capture, which runs at 2 MSPS. */
                    if (rx.data.payload.sdr_sample_rate)
                        local_pay.sdr_sample_rate  = rx.data.payload.sdr_sample_rate;
                }
                break;

            /* The three below are event-driven: downlinked the moment they
               arrive rather than merged into a periodic snapshot. */
            case TELEM_TYPE_THERMAL_EVT: {
#if OBC_DEBUG_TELEMETRY
                ESP_LOGI(TAG, "--- THERM EVT (0x310): max=%d.%02dC at (%u,%u) "
                         "area=%upx thresh=%d.%02dC saved=%u",
                         rx.data.thermal_evt.max_temp / 100,
                         abs(rx.data.thermal_evt.max_temp % 100),
                         rx.data.thermal_evt.hotspot_x, rx.data.thermal_evt.hotspot_y,
                         rx.data.thermal_evt.cluster_area_px,
                         rx.data.thermal_evt.threshold / 100,
                         abs(rx.data.thermal_evt.threshold % 100),
                         rx.data.thermal_evt.auto_saved);
#endif
                size_t n = serialize_thermal_evt(&rx.data.thermal_evt, payload_buf);
                send_ccsds_packet(APID_PAYLOAD_THERMAL_EVT, PUS_SVC_EVENT,
                                  PUS_SEV_MEDIUM, payload_buf, n, &thermevt_seq);
                break;
            }

            case TELEM_TYPE_PAYLOAD_ACK: {
#if OBC_DEBUG_TELEMETRY
                ESP_LOGI(TAG, "--- CMD ACK (0x320): seq=%u status=%u exec=%u \"%.*s\"",
                         rx.data.payload_ack.seq_num, rx.data.payload_ack.status,
                         rx.data.payload_ack.exec_state,
                         (int)rx.data.payload_ack.details_len,
                         rx.data.payload_ack.details);
#endif
                size_t n = serialize_payload_ack(&rx.data.payload_ack, payload_buf);
                send_ccsds_packet(APID_PAYLOAD_CMD_ACK, PUS_SVC_VERIFICATION,
                                  ack_subtype(rx.data.payload_ack.exec_state,
                                              rx.data.payload_ack.status),
                                  payload_buf, n, &ack_seq);
                break;
            }

            case TELEM_TYPE_COMINT: {
#if OBC_DEBUG_TELEMETRY
                ESP_LOGI(TAG, "--- COMINT (0x330): %lukHz pwr=%d.%ddB snr=%d.%ddB "
                         "bw=%ukHz mod=%u conf=%u%% doa=%d.%d valid=%u",
                         (unsigned long)rx.data.comint.carrier_khz,
                         rx.data.comint.rel_power_db / 10,
                         abs(rx.data.comint.rel_power_db % 10),
                         rx.data.comint.snr_db / 10, abs(rx.data.comint.snr_db % 10),
                         rx.data.comint.bw_khz, rx.data.comint.mod_class_id,
                         rx.data.comint.confidence_pct,
                         rx.data.comint.doa_bearing / 10,
                         abs(rx.data.comint.doa_bearing % 10),
                         rx.data.comint.doa_valid);
#endif
                size_t n = serialize_comint(&rx.data.comint, payload_buf);
                send_ccsds_packet(APID_PAYLOAD_COMINT, PUS_SVC_HOUSEKEEPING,
                                  PUS_ST3_HK_REPORT, payload_buf, n, &comint_seq);
                break;
            }
            }
        }

        TickType_t now = xTaskGetTickCount();

        /* PUS S1/S5 reports go out ahead of housekeeping and are never
           suppressed by mode: an event is exactly what the ground needs when
           the spacecraft has safed itself. Drain a few per pass so a burst
           cannot starve the cadence below. */
        for (int i = 0; i < 4; i++) {
            uint8_t rep[16];
            size_t n = pus_pop_report(rep, sizeof(rep));
            if (!n) break;
            uint8_t service = rep[0], subtype = rep[1];
            uint16_t apid = (service == PUS_SVC_EVENT) ? APID_TM_EVENT : APID_TM_VERIFY;
            uint16_t *seq = (service == PUS_SVC_EVENT) ? &evt_seq : &ver_seq;
            send_ccsds_packet(apid, service, subtype, rep + 2, n - 2, seq);
        }

        if ((now - last_eps) >= pdMS_TO_TICKS(obc_mode_tm_period_ms())) {
#if OBC_DEBUG_TELEMETRY
            /* BEFORE packetizing: decoded engineering values. */
            ESP_LOGI(TAG, "--- EPS (0x100): bat=%umV cur=%dmA obcT=%d.%02dC "
                     "status=0x%02X (sensors=0x%02X mode=%u)",
                     local_eps.battery_voltage, local_eps.battery_current,
                     local_eps.obc_temperature / 100, abs(local_eps.obc_temperature % 100),
                     local_eps.eps_status, local_eps.eps_status & 0x1F,
                     (local_eps.eps_status >> 5) & 0x03);
#endif
            size_t n = serialize_eps(&local_eps, payload_buf);
            send_ccsds_packet(APID_EPS_HEALTH, PUS_SVC_HOUSEKEEPING, PUS_ST3_HK_REPORT, payload_buf, n, &eps_seq);
            last_eps = now;
        }
        /* OBC housekeeping every 10 s. Deliberately decoupled from
           obc_mode_tm_period_ms(): if SAFE mode slows the science rate we
           still want to see whether the archive is alive. */
        if ((now - last_hk) >= pdMS_TO_TICKS(10000)) {
            sd_status_t sd;
            sd_get_status(&sd);

            obc_hk_payload_t hk = {
                .sd_mounted         = sd.mounted ? 1 : 0,
                .sd_file_index      = sd.file_index,
                .sd_packets_written = sd.packets_written,
                .sd_write_errors    = (sd.write_errors    > 65535U) ? 65535U : (uint16_t)sd.write_errors,
                .sd_packets_dropped = (sd.packets_dropped > 65535U) ? 65535U : (uint16_t)sd.packets_dropped,
                .sd_free_mb         = (sd.free_mb         > 65535U) ? 65535U : (uint16_t)sd.free_mb,
                .obc_uptime_s       = obc_time_uptime_s(),
            };
#if OBC_DEBUG_TELEMETRY
            ESP_LOGI(TAG, "--- OBC HK (0x110): sd=%s file=%u written=%lu err=%u drop=%u free=%uMB up=%lus",
                     hk.sd_mounted ? "MOUNTED" : "ABSENT", hk.sd_file_index,
                     (unsigned long)hk.sd_packets_written, hk.sd_write_errors,
                     hk.sd_packets_dropped, hk.sd_free_mb,
                     (unsigned long)hk.obc_uptime_s);
#endif
            size_t n = serialize_obc_hk(&hk, payload_buf);
            send_ccsds_packet(APID_OBC_HK, PUS_SVC_HOUSEKEEPING, PUS_ST3_HK_REPORT, payload_buf, n, &hk_seq);
            last_hk = now;
        }

        if ((now - last_att) >= pdMS_TO_TICKS(adcs_period_ms())) {
#if OBC_DEBUG_TELEMETRY
            ESP_LOGI(TAG, "--- ATT (0x200): q=[%d %d %d %d] lat=%ld lon=%ld alt=%ld fix=%u",
                     local_att.quaternion_w, local_att.quaternion_x,
                     local_att.quaternion_y, local_att.quaternion_z,
                     (long)local_att.gps_latitude, (long)local_att.gps_longitude,
                     (long)local_att.gps_altitude, local_att.gps_fix_status);
#endif
            size_t n = serialize_att(&local_att, payload_buf);
            send_ccsds_packet(APID_ATTITUDE_NAV, PUS_SVC_HOUSEKEEPING, PUS_ST3_HK_REPORT, payload_buf, n, &att_seq);
            last_att = now;
        }
        if ((now - last_raw) >= pdMS_TO_TICKS(adcs_period_ms())) {
#if OBC_DEBUG_TELEMETRY
            ESP_LOGI(TAG, "--- RAW (0x210): pres=0x%02X bno_a=[%d %d %d] mpu_a=[%d %d %d] "
                     "mag=[%d %d %d] bmpT=%d bmpP=%ld",
                     local_raw.present,
                     local_raw.bno_accel[0], local_raw.bno_accel[1], local_raw.bno_accel[2],
                     local_raw.mpu_accel[0], local_raw.mpu_accel[1], local_raw.mpu_accel[2],
                     local_raw.mag[0], local_raw.mag[1], local_raw.mag[2],
                     local_raw.bmp_temp, (long)local_raw.bmp_pressure);
#endif
            size_t n = serialize_sensor_raw(&local_raw, payload_buf);
            send_ccsds_packet(APID_SENSOR_RAW, PUS_SVC_HOUSEKEEPING, PUS_ST3_HK_REPORT, payload_buf, n, &raw_seq);
            last_raw = now;
        }
        /* x5, not 1 Hz. At SF7 a sun packet costs ~72 ms of airtime; emitting
           it every second pushed the total LoRa duty cycle from 31% to 38%
           for a reading that changes as slowly as the spacecraft rotates.
           Raise the rate here if coarse ADCS ever needs it. */
        if ((now - last_sun) >= pdMS_TO_TICKS(obc_mode_tm_period_ms() * 5)) {
#if OBC_DEBUG_TELEMETRY
            ESP_LOGI(TAG, "--- SUN (0x220): ch=[%u %u %u %u] mV az=%d.%d el=%d.%d "
                     "flags=0x%02X addr=0x%02X",
                     local_sun.ch_mv[0], local_sun.ch_mv[1],
                     local_sun.ch_mv[2], local_sun.ch_mv[3],
                     local_sun.azimuth / 10, abs(local_sun.azimuth % 10),
                     local_sun.elevation / 10, abs(local_sun.elevation % 10),
                     local_sun.flags, local_sun.i2c_addr);
#endif
            size_t n = serialize_sun(&local_sun, payload_buf);
            send_ccsds_packet(APID_SUN_SENSOR, PUS_SVC_HOUSEKEEPING, PUS_ST3_HK_REPORT,
                              payload_buf, n, &sun_seq);
            last_sun = now;
        }
        if ((now - last_pay) >= pdMS_TO_TICKS(obc_mode_tm_period_ms() * 5)) {
#if OBC_DEBUG_TELEMETRY
            ESP_LOGI(TAG, "--- PAY (0x300): pi5=%u cpu=%u%% mem=%u%% stor=%u%% cpuT=%d.%02dC "
                     "therm=[%d..%d avg %d] sdr=%u %luHz up=%lus sys=%u act=%u bat=%u",
                     local_pay.pi5_status, local_pay.cpu_load_pct, local_pay.mem_used_pct,
                     local_pay.storage_used_pct,
                     local_pay.cpu_temp / 100, abs(local_pay.cpu_temp % 100),
                     local_pay.thermal_cam_min_temp, local_pay.thermal_cam_max_temp,
                     local_pay.thermal_cam_avg_temp, local_pay.sdr_active,
                     (unsigned long)local_pay.sdr_center_frequency,
                     (unsigned long)local_pay.payload_uptime_s,
                     local_pay.system_state, local_pay.payload_activity,
                     local_pay.battery_ok);
#endif
            size_t n = serialize_pay(&local_pay, payload_buf);
            send_ccsds_packet(APID_PAYLOAD_DATA, PUS_SVC_HOUSEKEEPING, PUS_ST3_HK_REPORT, payload_buf, n, &pay_seq);
            last_pay = now;
        }
    }
}
