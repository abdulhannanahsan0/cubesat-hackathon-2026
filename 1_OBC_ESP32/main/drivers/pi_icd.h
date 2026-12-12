#ifndef PI_ICD_H
#define PI_ICD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/*
 * Raspberry Pi 5 payload ICD — binary framing shared with Artas's
 * sat_payload/comms/protocol_codec.py.
 *
 *   [0xAA][0x55][PROTO_VER][PKT_TYPE][SEQ_H][SEQ_L][LEN][payload...][CRC_H][CRC_L]
 *
 * All multi-byte fields big-endian. CRC-16/CCITT-FALSE (poly 0x1021,
 * init 0xFFFF, no reflection, xorout 0x0000) computed over PROTO_VER
 * through the last payload byte — the sync bytes are NOT covered.
 *
 * PROTO_VER gates the payload layouts, which change between the ICD as
 * originally shipped (v1) and the revised one Artas is implementing (v2,
 * see ~/Downloads/ICD_CHANGES_FOR_ARTAS.txt). Both are decoded, so the
 * link keeps working while he is mid-change.
 */

#define PI_ICD_SYNC1        0xAA
#define PI_ICD_SYNC2        0x55
#define PI_ICD_HDR_LEN      7        /* sync(2) + ver + type + seq(2) + len */
#define PI_ICD_CRC_LEN      2
#define PI_ICD_MAX_PAYLOAD  255
#define PI_ICD_MAX_FRAME    (PI_ICD_HDR_LEN + PI_ICD_MAX_PAYLOAD + PI_ICD_CRC_LEN)

#define PI_ICD_VER_1        0x01     /* as-shipped */
#define PI_ICD_VER_2        0x02     /* post-change-request */

typedef enum {
    PI_PKT_CMD_REQUEST = 0x01,   /* OBC -> Pi : "ACTION;k=v;k=v"        */
    PI_PKT_CMD_ACK     = 0x02,   /* Pi -> OBC : status, exec_state       */
    PI_PKT_TM_PERIODIC = 0x03,   /* Pi -> OBC : health                   */
    PI_PKT_TM_EVENT    = 0x04,   /* Pi -> OBC : thermal hotspot alert    */
    PI_PKT_TM_COMINT   = 0x05,   /* Pi -> OBC : bearing / carrier / AMC  */
    PI_PKT_HEARTBEAT   = 0x06,   /* Pi -> OBC : keepalive                */
    PI_PKT_TLM_ARCHIVE = 0x07,   /* OBC -> Pi : CCSDS packet to archive  */
    /* Task 3 payload chain — RF channel arbitration + live ADCS */
    PI_PKT_CHANNEL_REQ     = 0x08, /* Pi -> OBC : u8 kind, u32 bytes, u16 est_s   */
    PI_PKT_CHANNEL_GRANT   = 0x09, /* OBC -> Pi : u8 granted, u8 policy, u16 max_s */
    PI_PKT_CHANNEL_RELEASE = 0x0A, /* Pi -> OBC : u8 result, u32 bytes_sent       */
    PI_PKT_ADCS_UPDATE     = 0x0B, /* OBC -> Pi : 27-byte ADCS snapshot @ 5 Hz    */
} pi_pkt_type_t;

/* Pi execution states (CMD_ACK). Four arrive per command, not two. */
typedef enum {
    PI_EXEC_RECEIVED  = 0x01,
    PI_EXEC_STARTED   = 0x02,
    PI_EXEC_RUNNING   = 0x03,
    PI_EXEC_COMPLETED = 0x04,
    PI_EXEC_FAILED    = 0x05,
    PI_EXEC_TIMEOUT   = 0x06,
} pi_exec_state_t;

uint16_t pi_icd_crc16(const uint8_t *data, size_t len);

/* Build a frame. Returns total bytes written, or 0 if it will not fit. */
size_t pi_icd_encode(uint8_t *out, size_t out_cap, pi_pkt_type_t type,
                     uint16_t seq, const uint8_t *payload, uint8_t payload_len,
                     uint8_t proto_ver);

/* Streaming receiver. Feed bytes as they arrive; when a frame completes and
   its CRC validates, returns true and points *payload into the internal
   buffer (valid until the next pi_icd_rx_byte call). */
typedef struct {
    uint8_t  buf[PI_ICD_MAX_FRAME];
    uint16_t len;
    /* Bytes of a delivered frame still to be dropped. The payload pointer
       handed to the caller points into buf, so the frame cannot be shifted
       out until the caller is done with it — consumption is deferred to the
       start of the next call. */
    uint16_t consume;
    uint32_t crc_errors;
    uint32_t resyncs;
} pi_icd_rx_t;

void pi_icd_rx_reset(pi_icd_rx_t *rx);

bool pi_icd_rx_byte(pi_icd_rx_t *rx, uint8_t b,
                    pi_pkt_type_t *type, uint16_t *seq, uint8_t *proto_ver,
                    const uint8_t **payload, uint8_t *payload_len);

/* Big-endian scalar readers, used by the payload decoders. */
uint16_t pi_be_u16(const uint8_t *p);
uint32_t pi_be_u32(const uint8_t *p);
int16_t  pi_be_i16(const uint8_t *p);
float    pi_be_f32(const uint8_t *p);   /* v1 layouts are float32-heavy */

#endif /* PI_ICD_H */
