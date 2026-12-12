#include "decoder.h"
#include "pus_ids.h"
#include "ccsds_packet.h"
#include "config.h"

// Payload structs (packed)
typedef struct {
    uint16_t battery_voltage;       // mV
    int16_t  battery_current;       // mA
    int16_t  solar_panel_currents[6];// mA
    int16_t  obc_temperature;       // hundredths deg C
    uint8_t  eps_status;            // bitmask
} __attribute__((packed)) eps_health_payload_t;

typedef struct {
    int16_t  quaternion_w;          // × 16384
    int16_t  quaternion_x;
    int16_t  quaternion_y;
    int16_t  quaternion_z;
    int32_t  gps_latitude;          // deg × 10^7
    int32_t  gps_longitude;         // deg × 10^7
    int32_t  gps_altitude;          // mm
    uint8_t  gps_fix_status;
} __attribute__((packed)) attitude_nav_payload_t;

typedef struct {
    uint8_t  pi5_status;
    int16_t  thermal_cam_min_temp;  // hundredths deg C
    int16_t  thermal_cam_max_temp;
    int16_t  thermal_cam_avg_temp;
    uint32_t sdr_center_frequency;  // Hz
    uint32_t sdr_sample_rate;       // Hz
} __attribute__((packed)) payload_data_payload_t;

typedef struct {
    int32_t  latitude;       // deg × 10^7
    int32_t  longitude;      // deg × 10^7
    int32_t  altitude;       // mm
    uint16_t speed;          // mm/s
    uint8_t  num_satellites;
    uint8_t  fix_valid;
} __attribute__((packed)) gps_position_payload_t;

typedef struct {
    int8_t   rssi_last_rx;
    int8_t   snr_last_rx;
    uint16_t lora_tx_count;
    uint16_t lora_rx_count;
    uint8_t  gps_status;
    uint8_t  obc_link_status;
} __attribute__((packed)) cubesat_hk_payload_t;

typedef struct {
    uint8_t  cmd_id;
    uint8_t  status;    // 0=ACK, 1=NACK_INVALID, 2=NACK_FAILED
    uint16_t echo_id;
} __attribute__((packed)) tc_ack_payload_t;

static uint16_t read_be16(const uint8_t *buf) {
    return (uint16_t)((buf[0] << 8) | buf[1]);
}

static uint32_t read_be32(const uint8_t *buf) {
    return (uint32_t)((buf[0] << 24) | (buf[1] << 16) | (buf[2] << 8) | buf[3]);
}


void decode_telemetry(const uint8_t *packet, size_t length, float rssi, float snr) {
    if (length < 14) return;

    uint16_t crc_calc = calculate_crc16(packet, length - 2);
    uint16_t crc_recv = read_be16(packet + length - 2);
    if (crc_calc != crc_recv) {
        crcErrors++;
        return;
    }

    totalReceived++;

    uint16_t apid = ((packet[0] & 0x07) << 8) | packet[1];
    uint16_t seq = ((packet[2] & 0x3F) << 8) | packet[3];
    uint8_t type = (packet[0] >> 4) & 0x01;
    
    if (apid < 1024) apidCounts[apid]++;

    gs_last_rssi = rssi;
    gs_last_snr = snr;
    gs_last_apid = apid;

    /* PUS TM secondary header (11 bytes), not the old bespoke 6-byte one:
         [6] version  [7] service  [8] subtype  [9..10] msg counter
         [11..14] time seconds     [15..16] time ms
       User data therefore starts at 17, not 12. */
    uint8_t  pus_service = packet[7];
    uint8_t  pus_subtype = packet[8];
    uint32_t t_s  = read_be32(packet + 11);
    uint16_t t_ms = read_be16(packet + 15);

    const uint8_t *payload = packet + 6 + PUS_TM_SEC_HDR_LEN;
    size_t payload_len = length - 6 - PUS_TM_SEC_HDR_LEN - 2;

    char out[512];

    /* PUS S5 event report — surfaced as its own JSON type so the ground data
       system can log and alarm on it rather than treating it as opaque TM. */
    if (pus_service == PUS_SVC_EVENT && payload_len >= 6) {
        uint16_t eid = read_be16(payload);
        uint16_t p1  = read_be16(payload + 2);
        uint16_t p2  = read_be16(payload + 4);
        const char *sev = pus_subtype == PUS_SEV_HIGH   ? "HIGH"
                        : pus_subtype == PUS_SEV_MEDIUM ? "MEDIUM"
                        : pus_subtype == PUS_SEV_LOW    ? "LOW" : "INFO";
        snprintf(out, sizeof(out),
            "{\"type\":\"EVT\",\"apid\":\"0x%03X\",\"seq\":%u,\"t_s\":%lu,"
            "\"sev\":\"%s\",\"id\":%u,\"p1\":%u,\"p2\":%u,\"rssi\":%.1f,\"snr\":%.1f}",
            apid, seq, (unsigned long)t_s, sev, eid, p1, p2, rssi, snr);
        Serial.println(out);
        return;
    }

    /* The Pi 5 relay APIDs must be tested BEFORE the generic PUS service
       branches. 0x320 (command ACK) rides on service 1 and 0x310 (thermal
       alert) on service 5, so a service-first test decodes them as OBC
       telecommand verifications — and payload[0] is then the high byte of a
       sequence number, which is 0 for any seq below 256. That is where the
       phantom "TC 0x00" entries in the uplink log came from. Forward them
       whole and let the ground data system decommutate them properly. */
    if (apid == 0x310 || apid == 0x320 || apid == 0x330) {
        char hex[2 * 128 + 1];
        size_t n = (length < 128) ? length : 128;
        for (size_t i = 0; i < n; i++) sprintf(hex + i * 2, "%02X", packet[i]);
        hex[n * 2] = '\0';
        Serial.print("RAW_CCSDS:");
        Serial.println(hex);
        return;
    }

    /* PUS S1 telecommand verification */
    if (pus_service == PUS_SVC_VERIFICATION && payload_len >= 2) {
        bool ok = (pus_subtype == PUS_ST1_ACCEPT_OK || pus_subtype == PUS_ST1_EXEC_OK);
        snprintf(out, sizeof(out),
            "{\"type\":\"ACK\",\"cmd\":%u,\"status\":%u,\"subtype\":%u,"
            "\"failure\":%u,\"echo\":0}",
            payload[0], ok ? 0 : 1, pus_subtype, payload[1]);
        Serial.println(out);
        return;
    }
    if (apid == APID_EPS_HEALTH && payload_len == 19) {
        uint16_t bat_v = read_be16(payload);
        int16_t bat_i = (int16_t)read_be16(payload + 2);
        int16_t s0 = (int16_t)read_be16(payload + 4);
        int16_t s1 = (int16_t)read_be16(payload + 6);
        int16_t s2 = (int16_t)read_be16(payload + 8);
        int16_t s3 = (int16_t)read_be16(payload + 10);
        int16_t s4 = (int16_t)read_be16(payload + 12);
        int16_t s5 = (int16_t)read_be16(payload + 14);
        int16_t obc_temp = (int16_t)read_be16(payload + 16);
        uint8_t status = payload[18];
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x100\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"eps\":{\"bat_v\":%u,\"bat_i\":%d,\"sol\":[%d,%d,%d,%d,%d,%d],\"obc_temp\":%d,\"status\":%u}}",
            seq, t_s, t_ms, rssi, snr, bat_v, bat_i, s0, s1, s2, s3, s4, s5, obc_temp, status);
        Serial.println(out);
    } else if (apid == APID_OBC_HK && payload_len == 17) {
        uint8_t  sd_mounted = payload[0];
        uint16_t sd_file    = read_be16(payload + 1);
        uint32_t sd_written = read_be32(payload + 3);
        uint16_t sd_err     = read_be16(payload + 7);
        uint16_t sd_drop    = read_be16(payload + 9);
        uint16_t sd_free    = read_be16(payload + 11);
        uint32_t uptime     = read_be32(payload + 13);
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x110\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"obc_hk\":{\"sd_mounted\":%u,\"sd_file\":%u,\"sd_written\":%lu,\"sd_err\":%u,"
            "\"sd_drop\":%u,\"sd_free_mb\":%u,\"uptime\":%lu}}",
            seq, t_s, t_ms, rssi, snr, sd_mounted, sd_file,
            (unsigned long)sd_written, sd_err, sd_drop, sd_free, (unsigned long)uptime);
        Serial.println(out);
    } else if (apid == APID_ATTITUDE_NAV && payload_len == 8) {
        /* 8-byte form: quaternion only. The OBC dropped the GPS fields it
           never had a source for — position arrives as APID 0x400 from this
           board's own NEO-6M. */
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x200\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,"
            "\"rssi\":%.1f,\"snr\":%.1f,"
            "\"att\":{\"qw\":%d,\"qx\":%d,\"qy\":%d,\"qz\":%d}}",
            seq, t_s, t_ms, rssi, snr,
            (int16_t)read_be16(payload),     (int16_t)read_be16(payload + 2),
            (int16_t)read_be16(payload + 4), (int16_t)read_be16(payload + 6));
        Serial.println(out);
    } else if (apid == APID_ATTITUDE_NAV && payload_len == 21) {
        int16_t qw = (int16_t)read_be16(payload);
        int16_t qx = (int16_t)read_be16(payload + 2);
        int16_t qy = (int16_t)read_be16(payload + 4);
        int16_t qz = (int16_t)read_be16(payload + 6);
        int32_t lat = (int32_t)read_be32(payload + 8);
        int32_t lon = (int32_t)read_be32(payload + 12);
        int32_t alt = (int32_t)read_be32(payload + 16);
        uint8_t fix = payload[20];
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x200\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"att\":{\"qw\":%d,\"qx\":%d,\"qy\":%d,\"qz\":%d,\"lat\":%d,\"lon\":%d,\"alt\":%d,\"fix\":%u}}",
            seq, t_s, t_ms, rssi, snr, qw, qx, qy, qz, lat, lon, alt, fix);
        Serial.println(out);
    } else if (apid == APID_PAYLOAD_DATA && payload_len == 20) {
        // Pi 4 health + SDR (v2): status(1) cpu%(1) mem%(1) cpu_temp(2)
        // tmin(2) tmax(2) tavg(2) sdr_active(1) sdr_freq(4) sdr_rate(4)
        uint8_t pi5 = payload[0];
        uint8_t cpu = payload[1];
        uint8_t mem = payload[2];
        int16_t ctemp = (int16_t)read_be16(payload + 3);
        int16_t tmin = (int16_t)read_be16(payload + 5);
        int16_t tmax = (int16_t)read_be16(payload + 7);
        int16_t tavg = (int16_t)read_be16(payload + 9);
        uint8_t sdr_on = payload[11];
        uint32_t freq = read_be32(payload + 12);
        uint32_t rate = read_be32(payload + 16);
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x300\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"payload\":{\"pi5\":%u,\"cpu\":%u,\"mem\":%u,\"cpu_temp\":%d,\"therm_min\":%d,\"therm_max\":%d,\"therm_avg\":%d,\"sdr_on\":%u,\"sdr_freq\":%u,\"sdr_rate\":%u}}",
            seq, t_s, t_ms, rssi, snr, pi5, cpu, mem, ctemp, tmin, tmax, tavg, sdr_on, freq, rate);
        Serial.println(out);
    } else if (apid == APID_SENSOR_RAW && payload_len >= 43) {
        // Raw per-sensor triaxial: present(1) bno_a[6] bno_g[6] bno_m[6]
        // mpu_a[6] mpu_g[6] mag[6] bmp_t(2) bmp_p(4) [mag_age(2)]
        // Optional tail: imu_addr[2] imu_who[2] imu2_a[6] imu2_g[6]
        uint8_t pres = payload[0];
        int16_t v[18];
        for (int i = 0; i < 18; i++) v[i] = (int16_t)read_be16(payload + 1 + i * 2);
        int16_t bmp_t = (int16_t)read_be16(payload + 37);
        int32_t bmp_p = (int32_t)read_be32(payload + 39);
        uint16_t mag_age = (payload_len >= 45) ? read_be16(payload + 43) : 0;

        uint8_t imu_addr[2] = {0, 0};
        uint8_t imu_who[2]  = {0, 0};
        if (payload_len >= 49) {
            imu_addr[0] = payload[45]; imu_addr[1] = payload[46];
            imu_who[0]  = payload[47]; imu_who[1]  = payload[48];
        }

        int16_t imu2_v[6] = {0};
        bool have_imu2 = (payload_len >= 61 && imu_addr[1] != 0);
        if (have_imu2) {
            for (int i = 0; i < 6; i++) imu2_v[i] = (int16_t)read_be16(payload + 49 + i * 2);
        }

        if (have_imu2) {
            snprintf(out, sizeof(out),
                "{\"type\":\"TM\",\"apid\":\"0x210\",\"seq\":%u,\"t_s\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
                "\"raw\":{\"pres\":%u,"
                "\"bno_a\":[%d,%d,%d],\"bno_g\":[%d,%d,%d],\"bno_m\":[%d,%d,%d],"
                "\"mpu_a\":[%d,%d,%d],\"mpu_g\":[%d,%d,%d],\"mag\":[%d,%d,%d],"
                "\"bmp_t\":%d,\"bmp_p\":%d,\"mag_age\":%u,"
                "\"imu_addr\":[%u,%u],\"imu_who\":[%u,%u],"
                "\"imu2_a\":[%d,%d,%d],\"imu2_g\":[%d,%d,%d]}}",
                seq, t_s, rssi, snr, pres,
                v[0],v[1],v[2], v[3],v[4],v[5], v[6],v[7],v[8],
                v[9],v[10],v[11], v[12],v[13],v[14], v[15],v[16],v[17],
                bmp_t, (int)bmp_p, mag_age,
                imu_addr[0], imu_addr[1], imu_who[0], imu_who[1],
                imu2_v[0], imu2_v[1], imu2_v[2], imu2_v[3], imu2_v[4], imu2_v[5]);
        } else if (payload_len >= 49) {
            snprintf(out, sizeof(out),
                "{\"type\":\"TM\",\"apid\":\"0x210\",\"seq\":%u,\"t_s\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
                "\"raw\":{\"pres\":%u,"
                "\"bno_a\":[%d,%d,%d],\"bno_g\":[%d,%d,%d],\"bno_m\":[%d,%d,%d],"
                "\"mpu_a\":[%d,%d,%d],\"mpu_g\":[%d,%d,%d],\"mag\":[%d,%d,%d],"
                "\"bmp_t\":%d,\"bmp_p\":%d,\"mag_age\":%u,"
                "\"imu_addr\":[%u,%u],\"imu_who\":[%u,%u]}}",
                seq, t_s, rssi, snr, pres,
                v[0],v[1],v[2], v[3],v[4],v[5], v[6],v[7],v[8],
                v[9],v[10],v[11], v[12],v[13],v[14], v[15],v[16],v[17],
                bmp_t, (int)bmp_p, mag_age,
                imu_addr[0], imu_addr[1], imu_who[0], imu_who[1]);
        } else {
            snprintf(out, sizeof(out),
                "{\"type\":\"TM\",\"apid\":\"0x210\",\"seq\":%u,\"t_s\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
                "\"raw\":{\"pres\":%u,"
                "\"bno_a\":[%d,%d,%d],\"bno_g\":[%d,%d,%d],\"bno_m\":[%d,%d,%d],"
                "\"mpu_a\":[%d,%d,%d],\"mpu_g\":[%d,%d,%d],\"mag\":[%d,%d,%d],"
                "\"bmp_t\":%d,\"bmp_p\":%d,\"mag_age\":%u}}",
                seq, t_s, rssi, snr, pres,
                v[0],v[1],v[2], v[3],v[4],v[5], v[6],v[7],v[8],
                v[9],v[10],v[11], v[12],v[13],v[14], v[15],v[16],v[17],
                bmp_t, (int)bmp_p, mag_age);
        }
        Serial.println(out);
    } else if (apid == APID_SUN_SENSOR && payload_len >= 14) {
        uint16_t ch0 = read_be16(payload);
        uint16_t ch1 = read_be16(payload + 2);
        uint16_t ch2 = read_be16(payload + 4);
        uint16_t ch3 = read_be16(payload + 6);
        int16_t az = (int16_t)read_be16(payload + 8);
        int16_t el = (int16_t)read_be16(payload + 10);
        uint8_t flags = payload[12];
        uint8_t addr = payload[13];
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x220\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"sun\":{\"ch\":[%u,%u,%u,%u],\"az\":%d,\"el\":%d,\"flags\":%u,\"addr\":%u}}",
            seq, t_s, t_ms, rssi, snr, ch0, ch1, ch2, ch3, az, el, flags, addr);
        Serial.println(out);
    } else if (apid == APID_GPS_POSITION && payload_len == 16) {
        // Wire format (big-endian): lat(4) lon(4) alt(4) speed(2) sats(1) fix(1) = 16 bytes
        int32_t lat = (int32_t)read_be32(payload);
        int32_t lon = (int32_t)read_be32(payload + 4);
        int32_t alt = (int32_t)read_be32(payload + 8);
        uint16_t spd = read_be16(payload + 12);
        uint8_t sats = payload[14];
        uint8_t fix = payload[15];
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x400\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"gps\":{\"lat\":%d,\"lon\":%d,\"alt\":%d,\"spd\":%u,\"sats\":%u,\"fix\":%u}}",
            seq, t_s, t_ms, rssi, snr, lat, lon, alt, spd, sats, fix);
        Serial.println(out);
    } else if (apid == APID_CUBESAT_HK && payload_len == 8) {
        int8_t cs_rssi = (int8_t)payload[0];
        int8_t cs_snr = (int8_t)payload[1];
        uint16_t tx_cnt = read_be16(payload + 2);
        uint16_t rx_cnt = read_be16(payload + 4);
        uint8_t gps_st = payload[6];
        uint8_t obc_st = payload[7];
        snprintf(out, sizeof(out),
            "{\"type\":\"TM\",\"apid\":\"0x500\",\"seq\":%u,\"t_s\":%u,\"t_ms\":%u,\"rssi\":%.1f,\"snr\":%.1f,"
            "\"hk\":{\"cs_rssi\":%d,\"cs_snr\":%d,\"tx_cnt\":%u,\"rx_cnt\":%u,\"gps_st\":%u,\"obc_st\":%u}}",
            seq, t_s, t_ms, rssi, snr, cs_rssi, cs_snr, tx_cnt, rx_cnt, gps_st, obc_st);
        Serial.println(out);
    } else if (apid == APID_TC_ACK && payload_len >= 4) {
        uint8_t cmd = payload[0];
        uint8_t status = payload[1];
        uint16_t echo = read_be16(payload + 2);
        /* status 0 = accepted by the Heltec. Without a subtype the ground
           station defaulted to 0, which it reads as "executed, failed". */
        snprintf(out, sizeof(out),
                 "{\"type\":\"ACK\",\"cmd\":%u,\"status\":%u,\"subtype\":%u,\"echo\":%u}",
                 cmd, status, status == 0 ? 1 : 2, echo);
        Serial.println(out);
    } else {
        /* Anything this decoder has no typed case for — the Pi 5 relay
           packets (0x310 thermal event, 0x320 command ACK, 0x330 COMINT)
           among them — is forwarded as the COMPLETE frame, headers and CRC
           included, on a RAW_CCSDS line. The ground data system already
           decommutates those APIDs and re-verifies the CRC end to end.
           The old fallback emitted only the payload, truncated to 60 bytes
           and stripped of its headers, which the GDS could not decode at
           all: every payload packet reached the ground and was discarded. */
        char hex[2 * 128 + 1];
        size_t n = (length < 128) ? length : 128;
        for (size_t i = 0; i < n; i++) sprintf(hex + i * 2, "%02X", packet[i]);
        hex[n * 2] = '\0';
        Serial.print("RAW_CCSDS:");
        Serial.println(hex);
    }
}
