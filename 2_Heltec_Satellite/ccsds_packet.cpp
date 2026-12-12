#include "ccsds_packet.h"
#include "pus_ids.h"
#include "config.h"

//
// FIX: Payload structs were previously memcpy'd raw into the packet, which
// emitted multi-byte fields in ESP32 native little-endian order — while the
// ground station decoder and the Python dashboard both read big-endian per
// the CCSDS spec. All GPS coordinates, HK counters and ACK echo IDs arrived
// byte-swapped. Payloads are now serialized field-by-field, big-endian.
//

uint16_t crc16_ccitt(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8; bit++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t gps_payload_serialize(const gps_position_payload_t *g, uint8_t *out) {
    be32_write(out + 0,  (uint32_t)g->latitude);
    be32_write(out + 4,  (uint32_t)g->longitude);
    be32_write(out + 8,  (uint32_t)g->altitude);
    be16_write(out + 12, g->speed);
    out[14] = g->num_satellites;
    out[15] = g->fix_valid;
    return GPS_POSITION_WIRE_SIZE;
}

size_t hk_payload_serialize(const cubesat_hk_payload_t *h, uint8_t *out) {
    out[0] = (uint8_t)h->rssi_last_rx;
    out[1] = (uint8_t)h->snr_last_rx;
    be16_write(out + 2, h->link_tx_count);
    be16_write(out + 4, h->link_rx_count);
    out[6] = h->gps_status;
    out[7] = h->obc_link_status;
    return CUBESAT_HK_WIRE_SIZE;
}

size_t tc_ack_serialize(const tc_ack_payload_t *a, uint8_t *out) {
    out[0] = a->cmd_id;
    out[1] = a->status;
    be16_write(out + 2, a->echo_id);
    return TC_ACK_WIRE_SIZE;
}

static uint16_t seq_count = 0;

void build_ccsds_packet(uint8_t* buffer, size_t* out_len, uint16_t apid, uint8_t type, const uint8_t* payload, size_t payload_len) {
    ccsds_primary_header_t* pri = (ccsds_primary_header_t*)buffer;

    pri->version_type_sec_apid1 = ((type & 0x01) << 4) | 0x08 | ((apid >> 8) & 0x07);
    pri->apid_lsb = apid & 0xFF;
    pri->seq_flags_count1 = 0xC0 | ((seq_count >> 8) & 0x3F);
    pri->seq_count_lsb = seq_count & 0xFF;
    seq_count = (seq_count + 1) & 0x3FFF;

    /* PUS TM secondary header (11 bytes), matching the OBC packetizer and the
       ground decoder. This used to write the old bespoke 6-byte time stamp,
       which silently broke the satellite's OWN packets (GPS 0x400, HK 0x500)
       when the rest of the link moved to PUS: the decoder reads user data at
       offset 17 and was still being handed it at 12. */
    uint16_t data_length = PUS_TM_SEC_HDR_LEN + payload_len + 2 - 1;
    pri->data_length_msb = (data_length >> 8) & 0xFF;
    pri->data_length_lsb = data_length & 0xFF;

    uint32_t t_sec = uptime_seconds;
    uint16_t t_msec = millis() % 1000;

    /* Housekeeping-style reports from this board are service 3 subtype 25,
       the same classification the OBC uses for its own HK. */
    static uint16_t pus_counter = 0;
    size_t offset = sizeof(ccsds_primary_header_t);
    buffer[offset++] = PUS_VERSION_TM;
    buffer[offset++] = PUS_SVC_HOUSEKEEPING;
    buffer[offset++] = PUS_ST3_HK_REPORT;
    be16_write(&buffer[offset], pus_counter++); offset += 2;
    be32_write(&buffer[offset], t_sec);  offset += 4;
    be16_write(&buffer[offset], t_msec); offset += 2;

    if (payload != nullptr && payload_len > 0) {
        memcpy(&buffer[offset], payload, payload_len);
        offset += payload_len;
    }

    uint16_t crc = crc16_ccitt(buffer, offset);
    be16_write(&buffer[offset], crc);
    offset += 2;

    if (out_len != nullptr) *out_len = offset;
}
