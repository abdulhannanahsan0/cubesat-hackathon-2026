#ifndef CCSDS_PACKET_H
#define CCSDS_PACKET_H

#include <Arduino.h>

// CCSDS Primary Header
typedef struct {
    uint8_t version_type_sec_apid1; // version(3), type(1), sec_hdr(1), apid_msb(3)
    uint8_t apid_lsb;               // apid_lsb(8)
    uint8_t seq_flags_count1;       // seq_flags(2), seq_count_msb(6)
    uint8_t seq_count_lsb;          // seq_count_lsb(8)
    uint8_t data_length_msb;        // data_length_msb(8)
    uint8_t data_length_lsb;        // data_length_lsb(8)
} __attribute__((packed)) ccsds_primary_header_t;

// CCSDS Secondary Header
typedef struct {
    uint32_t seconds;
    uint16_t milliseconds;
} __attribute__((packed)) ccsds_secondary_header_t;

// Logical payload structs (host order — serialize before transmission!)
typedef struct {
    int32_t  latitude;       // deg * 10^7
    int32_t  longitude;      // deg * 10^7
    int32_t  altitude;       // mm above MSL
    uint16_t speed;          // mm/s ground speed
    uint8_t  num_satellites;
    uint8_t  fix_valid;      // 0=no fix, 1=valid
} gps_position_payload_t;
#define GPS_POSITION_WIRE_SIZE 16

typedef struct {
    int8_t   rssi_last_rx;
    int8_t   snr_last_rx;
    uint16_t link_tx_count;
    uint16_t link_rx_count;
    uint8_t  gps_status;      // 0=no init, 1=searching, 2=fix
    uint8_t  obc_link_status; // 0=timeout, 1=active
} cubesat_hk_payload_t;
#define CUBESAT_HK_WIRE_SIZE 8

typedef struct {
    uint8_t  cmd_id;
    uint8_t  status;          // 0=ACK, 1=NACK_INVALID, 2=NACK_FAILED
    uint16_t echo_id;
} tc_ack_payload_t;
#define TC_ACK_WIRE_SIZE 4

// Big-endian field writers
static inline void be16_write(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }
static inline void be32_write(uint8_t *p, uint32_t v) {
    p[0] = v >> 24; p[1] = (v >> 16) & 0xFF; p[2] = (v >> 8) & 0xFF; p[3] = v & 0xFF;
}
static inline uint16_t be16_read(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }

// Serializers: explicit big-endian wire format (matches GS decoder & dashboard)
size_t gps_payload_serialize(const gps_position_payload_t *g, uint8_t *out);
size_t hk_payload_serialize(const cubesat_hk_payload_t *h, uint8_t *out);
size_t tc_ack_serialize(const tc_ack_payload_t *a, uint8_t *out);

uint16_t crc16_ccitt(const uint8_t *data, size_t length);
void build_ccsds_packet(uint8_t* buffer, size_t* out_len, uint16_t apid, uint8_t type, const uint8_t* payload, size_t payload_len);

#endif // CCSDS_PACKET_H
