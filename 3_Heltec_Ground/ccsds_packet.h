#ifndef CCSDS_PACKET_H
#define CCSDS_PACKET_H

#include <Arduino.h>

#define CCSDS_TYPE_TM 0
#define CCSDS_TYPE_TC 1

struct __attribute__((packed)) CcsdsPrimaryHeader {
    uint8_t version_type_sec_apid_hi; // version(3)=000 | type(1) | sec_hdr_flag(1)=1 | APID(3 hi)
    uint8_t apid_lo;                  // APID(8 lo)
    uint8_t seq_flags_count_hi;       // seq_flags(2)=11 | seq_count(6 hi)
    uint8_t seq_count_lo;             // seq_count(8 lo)
    uint16_t data_length;             // (sec_hdr + payload + CRC) - 1
};

struct __attribute__((packed)) CcsdsSecondaryHeader {
    uint32_t seconds;
    uint16_t milliseconds;
};

// CRC-16-CCITT (poly 0x1021, init 0xFFFF)
uint16_t calculate_crc16(const uint8_t *data, size_t length);

#endif // CCSDS_PACKET_H
