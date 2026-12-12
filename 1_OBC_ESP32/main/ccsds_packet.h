#ifndef CCSDS_PACKET_H
#define CCSDS_PACKET_H

#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>   /* abs() used by debug prints */

/* ---------------------------------------------------------------------------
 * OBC telemetry debug: when 1, the packetizer prints, on the OBC USB serial
 * monitor, each telemetry frame TWICE:
 *   "--- EPS (0x100): bat=... "   the decoded values BEFORE packetizing
 *   "TX  APID 0x100 ... | 08 00 ..."  the raw CCSDS bytes AFTER packetizing
 * Set to 0 for flight to save airtime on the console UART.
 * ------------------------------------------------------------------------- */
#ifndef OBC_DEBUG_TELEMETRY
#define OBC_DEBUG_TELEMETRY 1
#endif

// CCSDS Application Process Identifiers (APID)
#define APID_EPS_HEALTH     0x100  // APID for Health, EPS, Power monitors
#define APID_ATTITUDE_NAV   0x200  // APID for BNO055 IMU, DS3231, NEO-6M GPS
#define APID_PAYLOAD_DATA   0x300  // APID for Pi 4 health + SDR + thermal metadata
#define APID_SENSOR_RAW     0x210  // APID for per-sensor raw triaxial data
#define APID_TM_VERIFY      0x001  // PUS S1 telecommand verification reports
#define APID_TM_EVENT       0x005  // PUS S5 onboard event reports
#define APID_OBC_HK         0x110  // OBC housekeeping: SD archive health + uptime
#define APID_PAYLOAD_THERMAL_EVT 0x310  // Pi thermal hotspot alert  (TM_EVENT)
#define APID_PAYLOAD_CMD_ACK     0x320  // Pi command lifecycle ACK  (CMD_ACK)
#define APID_PAYLOAD_COMINT      0x330  // Pi COMINT result          (TM_COMINT)
#define APID_SUN_SENSOR          0x220  // ADS1115 photodiode coarse sun sensor

// CCSDS Packet Type
#define CCSDS_TYPE_TELEMETRY    0
#define CCSDS_TYPE_TELECOMMAND  1

// CCSDS Sequence Flags
#define CCSDS_SEQ_STANDALONE    3  // 0b11: Standalone packet

// Primary Header Struct (logical fields)
typedef struct {
    uint8_t version;        // 3 bits
    uint8_t type;           // 1 bit
    uint8_t sec_hdr_flag;   // 1 bit
    uint16_t apid;          // 11 bits
    uint8_t seq_flags;      // 2 bits
    uint16_t seq_count;     // 14 bits
    uint16_t data_length;   // 16 bits (size of data field in bytes - 1)
} ccsds_primary_header_t;

// Secondary Header Struct (logical fields)
typedef struct {
    uint32_t seconds;       // 32-bit Epoch Time (UTC seconds)
    uint16_t milliseconds;  // 16-bit Millisecond remainder
} ccsds_secondary_header_t;

// 1. APID_EPS_HEALTH Payload
typedef struct {
    uint16_t battery_voltage;       // mV
    int16_t battery_current;        // mA
    int16_t solar_panel_currents[6];// mA (6 panels)
    int16_t obc_temperature;        // hundredths of deg C (23.45C -> 2345)
    uint8_t eps_status;             // bitmask for regulators & BMS state
} __attribute__((packed)) eps_health_payload_t;

// 1b. APID_OBC_HK Payload — OBC housekeeping (17 bytes on wire)
/* Separate from APID_EPS_HEALTH deliberately: 0x100 has a frozen wire format
   the ground station already parses, and SD archive health is OBC state, not
   power state. Emitted at 1/10th the sensor rate — housekeeping does not
   need 1 Hz and LoRa airtime is the scarce resource. */
typedef struct {
    uint8_t  sd_mounted;            // 0 = no archive, 1 = mounted and writing
    uint16_t sd_file_index;         // current /sdcard/TLMnnnn.BIN
    uint32_t sd_packets_written;    // packets successfully archived since boot
    uint16_t sd_write_errors;       // short/failed writes (saturates at 65535)
    uint16_t sd_packets_dropped;    // dropped because the queue was full
    uint16_t sd_free_mb;            // free space, MB (saturates at 65535)
    uint32_t obc_uptime_s;          // monotonic seconds since boot
} __attribute__((packed)) obc_hk_payload_t;

/* ---- Pi 5 payload packets, relayed from Artas's ICD into CCSDS ----
   Scaled integers throughout: his v1 wire format is float32-heavy, which
   costs 22-25 bytes a packet on a link where airtime is the scarce
   resource. Converting once here means the ground never sees a float. */

// 5. APID_PAYLOAD_THERMAL_EVT — MLX90640 hotspot alert (13 bytes)
typedef struct {
    int16_t  max_temp;              // hundredths of degC
    int16_t  min_temp;
    int16_t  avg_temp;
    uint8_t  hotspot_x;             // 32x24 grid, so a byte each
    uint8_t  hotspot_y;
    uint16_t cluster_area_px;
    int16_t  threshold;             // hundredths of degC
    uint8_t  auto_saved;
} __attribute__((packed)) thermal_event_payload_t;

// 6. APID_PAYLOAD_CMD_ACK — command lifecycle (21 bytes)
/* Four of these arrive per command (RECEIVED/STARTED/RUNNING/COMPLETED),
   so the ground must key on seq_num and update in place, not append. */
typedef struct {
    uint16_t seq_num;
    uint8_t  status;                // CommandStatus enum
    uint8_t  exec_state;            // ExecutionState enum
    uint8_t  details_len;
    /* 48, was 16. The payload's ack text is genuinely informative — capture
       filenames and sizes, failure reasons, and "WIFI_READY|IP=192.168.4.1:8080"
       — and 16 characters cut all of it off mid-word ("WIFI_READY|IP=19").
       Artas transmits the full string and the OBC receives it intact; it was
       lost only here. Costs ~32 bytes on four acks per command, and acks are
       event-driven rather than periodic, so it buys readable command
       responses for airtime we only spend while actually commanding. */
    char     details[48];
} __attribute__((packed)) payload_ack_payload_t;
#define PAYLOAD_ACK_DETAILS_LEN 48

// 7. APID_PAYLOAD_COMINT — SDR detection + DOA (15 bytes)
typedef struct {
    uint32_t carrier_khz;           // kHz: uint32 in Hz overflows past 4.29 GHz
    int16_t  rel_power_db;          // dB x 10
    int16_t  snr_db;                // dB x 10
    uint16_t bw_khz;
    uint8_t  mod_class_id;          // index into Artas's 24-class ONNX table
    uint8_t  confidence_pct;
    int16_t  doa_bearing;           // degrees x 10
    uint8_t  doa_valid;
} __attribute__((packed)) comint_payload_t;

// 2. APID_ATTITUDE_NAV Payload
typedef struct {
    int16_t quaternion_w;           // Scaled by 16384 (q * 16384)
    int16_t quaternion_x;           // Scaled by 16384
    int16_t quaternion_y;           // Scaled by 16384
    int16_t quaternion_z;           // Scaled by 16384
    /* DEPRECATED on the wire as of the 8-byte 0x200 format: the OBC has no
       GNSS. Position comes from the Heltec's own APID 0x400. These members
       remain only so the merge path compiles if a receiver is ever added. */
    int32_t gps_latitude;           // Scaled by 10^7
    int32_t gps_longitude;          // Scaled by 10^7
    int32_t gps_altitude;           // mm
    uint8_t gps_fix_status;         // Fix type / satellite count
} __attribute__((packed)) attitude_nav_payload_t;

// 3. APID_PAYLOAD_DATA Payload — Pi 4 health + SDR + thermal (20 bytes on wire)
typedef struct {
    uint8_t pi5_status;             // 0: Off/silent, 1: Booted/idle, 2: SDR active
    uint8_t cpu_load_pct;           // Pi CPU load 0-100 %
    uint8_t mem_used_pct;           // Pi RAM used 0-100 %
    int16_t cpu_temp;               // Pi CPU temp, hundredths of deg C
    int16_t thermal_cam_min_temp;   // hundredths of deg C
    int16_t thermal_cam_max_temp;   // hundredths of deg C
    int16_t thermal_cam_avg_temp;   // hundredths of deg C
    uint8_t sdr_active;             // 0/1
    uint32_t sdr_center_frequency;  // Hz
    uint32_t sdr_sample_rate;       // Hz
    /* ---- ICD v2 additions -------------------------------------------
       Artas's TM_PERIODIC carries eight fields; the first version of this
       struct had room for four and silently dropped the rest. These are
       the other four, kept in his units so nothing is reinterpreted on
       the way through. system_state is his SystemState enum (0 BOOTING,
       1 NORMAL, 2 SAFE_MODE, 3 FAULT, 4 SHUTDOWN) and is deliberately
       separate from pi5_status, which stays the OBC's own view of whether
       the payload link is alive. */
    uint8_t  storage_used_pct;      // Pi card used 0-100 %
    uint32_t payload_uptime_s;      // seconds since the payload service booted
    uint8_t  system_state;          // Artas's SystemState enum
    uint8_t  payload_activity;      // Artas's PayloadActivity enum
    uint8_t  battery_ok;            // 0/1 as reported by the payload
} __attribute__((packed)) payload_data_payload_t;
#define PAYLOAD_DATA_WIRE_SIZE 28

// 4b. APID_SUN_SENSOR — ADS1115 coarse sun sensor (14 bytes on wire)
/* Four photodiodes on 9.1k loads, read single-ended. The raw channels are
   always reported so the data stays useful whatever the mounting geometry
   turns out to be; azimuth/elevation are derived on the OBC from the
   opposing-pair differences and are only meaningful once SUN_GEOMETRY below
   matches how the diodes are actually mounted. */
typedef struct {
    uint16_t ch_mv[4];              // per-diode millivolts at the ADC
    int16_t  azimuth;               // degrees x 10, 0 = +X face, CCW positive
    int16_t  elevation;             // degrees x 10, 90 = sun on boresight
    uint8_t  flags;                 // bit0 valid, bit1 eclipse, bit2 saturated
    uint8_t  i2c_addr;              // 0 = ADC absent, else 0x48-0x4B
} __attribute__((packed)) sun_sensor_payload_t;
#define SUN_SENSOR_WIRE_SIZE 14
#define SUN_FLAG_VALID     (1u << 0)
#define SUN_FLAG_ECLIPSE   (1u << 1)
#define SUN_FLAG_SATURATED (1u << 2)

// 4. APID_SENSOR_RAW Payload — every I2C0 sensor, raw triaxial (45 bytes on wire)
// present bitmap: bit0 BNO055, bit1 BMP180, bit2 MPU9250, bit3 MAG,
//                 bit4 reserved (always 0), bit5 MAG-is-QMC5883L (else HMC5883L)
typedef struct {
    uint8_t present;
    int16_t bno_accel[3];   // 1 LSB = 1 cm/s^2  (BNO055 native 100 LSB per m/s^2)
    int16_t bno_gyro[3];    // 1 LSB = 1/16 dps
    int16_t bno_mag[3];     // 1 LSB = 1/16 uT
    int16_t mpu_accel[3];   // raw LSB, +/-2g  (16384 LSB/g)
    int16_t mpu_gyro[3];    // raw LSB, +/-250 dps (131 LSB/dps)
    int16_t mag[3];         // raw LSB: HMC 1090 LSB/gauss | QMC 12000 LSB/gauss
    int16_t bmp_temp;       // hundredths of deg C
    int32_t bmp_pressure;   // Pa
    uint16_t bno_mag_age_s;   /* seconds since the mag field was sampled */
    uint8_t  bno_count;       /* BNO055s averaged (last byte on the wire: payload 50 or 62 bytes) */

    /* --- appended, see SENSOR_RAW_WIRE_* below ---------------------------
       Which part sits in each IMU slot. addr 0 = slot empty; who is the raw
       WHO_AM_I: 0x68 MPU6050 (the IMU inside a GY-87/HW-123), 0x70 MPU6500,
       0x60 clone, 0x71/0x73 MPU925x. Without these the ground cannot tell an
       HW-123 from a standalone MPU6500 — both used to arrive as "MPU". */
    uint8_t imu_addr[2];
    uint8_t imu_who[2];

    /* Second IMU's raw block, same units as mpu_accel/mpu_gyro. Only present
       on the wire when imu_addr[1] is non-zero. */
    int16_t imu2_accel[3];
    int16_t imu2_gyro[3];
} __attribute__((packed)) sensor_raw_payload_t;
/* Three legal lengths, oldest first. The packet is length-gated rather than
   fixed so a single fitted IMU costs no extra airtime, exactly as the Pi ICD
   is length-gated: a reader takes the fields the length says are there. */
#define SENSOR_RAW_WIRE_SIZE      45   /* legacy: no identity, no 2nd IMU  */
#define SENSOR_RAW_WIRE_SIZE_ID   49   /* + imu_addr[2], imu_who[2]        */
#define SENSOR_RAW_WIRE_SIZE_FULL 61   /* + imu2 accel/gyro                */

/**
 * @brief Computes standard CRC-16-CCITT (poly 0x1021, init 0xFFFF)
 */
static inline uint16_t ccsds_compute_crc(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Serializes the CCSDS Primary Header into a byte buffer (6 bytes)
 */
static inline void ccsds_serialize_primary_header(const ccsds_primary_header_t *hdr, uint8_t *buf) {
    buf[0] = ((hdr->version & 0x07) << 5) |
             ((hdr->type & 0x01) << 4) |
             ((hdr->sec_hdr_flag & 0x01) << 3) |
             (((hdr->apid) >> 8) & 0x07);
    buf[1] = hdr->apid & 0xFF;
    buf[2] = ((hdr->seq_flags & 0x03) << 6) |
             (((hdr->seq_count) >> 8) & 0x3F);
    buf[3] = hdr->seq_count & 0xFF;
    buf[4] = (hdr->data_length >> 8) & 0xFF;
    buf[5] = hdr->data_length & 0xFF;
}

/**
 * @brief Serializes the CCSDS Secondary Header into a byte buffer (6 bytes)
 */
static inline void ccsds_serialize_secondary_header(const ccsds_secondary_header_t *hdr, uint8_t *buf) {
    buf[0] = (hdr->seconds >> 24) & 0xFF;
    buf[1] = (hdr->seconds >> 16) & 0xFF;
    buf[2] = (hdr->seconds >> 8) & 0xFF;
    buf[3] = hdr->seconds & 0xFF;
    buf[4] = (hdr->milliseconds >> 8) & 0xFF;
    buf[5] = hdr->milliseconds & 0xFF;
}

#endif // CCSDS_PACKET_H
