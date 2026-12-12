#include "pi_icd.h"
#include <string.h>

uint16_t pi_icd_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint16_t pi_be_u16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
int16_t  pi_be_i16(const uint8_t *p) { return (int16_t)pi_be_u16(p); }

uint32_t pi_be_u32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |  (uint32_t)p[3];
}

float pi_be_f32(const uint8_t *p)
{
    uint32_t u = pi_be_u32(p);
    float f;
    memcpy(&f, &u, sizeof(f));      /* not a cast: avoids strict-aliasing UB */
    return f;
}

size_t pi_icd_encode(uint8_t *out, size_t out_cap, pi_pkt_type_t type,
                     uint16_t seq, const uint8_t *payload, uint8_t payload_len,
                     uint8_t proto_ver)
{
    size_t total = PI_ICD_HDR_LEN + payload_len + PI_ICD_CRC_LEN;
    if (out == NULL || out_cap < total) return 0;
    if (payload_len && payload == NULL)  return 0;

    out[0] = PI_ICD_SYNC1;
    out[1] = PI_ICD_SYNC2;
    out[2] = proto_ver;
    out[3] = (uint8_t)type;
    out[4] = (uint8_t)(seq >> 8);
    out[5] = (uint8_t)(seq & 0xFF);
    out[6] = payload_len;
    if (payload_len) memcpy(out + PI_ICD_HDR_LEN, payload, payload_len);

    /* CRC covers PROTO_VER .. last payload byte — sync bytes excluded. */
    uint16_t crc = pi_icd_crc16(out + 2, (size_t)(4 + 1 + payload_len));
    out[PI_ICD_HDR_LEN + payload_len]     = (uint8_t)(crc >> 8);
    out[PI_ICD_HDR_LEN + payload_len + 1] = (uint8_t)(crc & 0xFF);
    return total;
}

void pi_icd_rx_reset(pi_icd_rx_t *rx)
{
    if (rx) { rx->len = 0; rx->consume = 0; rx->crc_errors = 0; rx->resyncs = 0; }
}

/* Drop one byte from the front and hunt for the next sync pair. Keeping the
   remainder rather than clearing outright matters: a corrupt frame may be
   immediately followed by a good one, and his agent transmits back to back. */
static void rx_slide(pi_icd_rx_t *rx)
{
    if (rx->len == 0) return;
    memmove(rx->buf, rx->buf + 1, (size_t)(rx->len - 1));
    rx->len--;
    rx->resyncs++;
}

bool pi_icd_rx_byte(pi_icd_rx_t *rx, uint8_t b,
                    pi_pkt_type_t *type, uint16_t *seq, uint8_t *proto_ver,
                    const uint8_t **payload, uint8_t *payload_len)
{
    if (rx == NULL) return false;

    /* Retire the frame handed out last call, now that the caller is done. */
    if (rx->consume) {
        uint16_t n = rx->consume;
        rx->consume = 0;
        if (n >= rx->len) {
            rx->len = 0;
        } else {
            memmove(rx->buf, rx->buf + n, (size_t)(rx->len - n));
            rx->len = (uint16_t)(rx->len - n);
        }
    }

    if (rx->len >= PI_ICD_MAX_FRAME) rx_slide(rx);
    rx->buf[rx->len++] = b;

    for (;;) {
        /* Hunt for the sync pair at the head of the buffer. */
        if (rx->len >= 1 && rx->buf[0] != PI_ICD_SYNC1) { rx_slide(rx); continue; }
        if (rx->len >= 2 && rx->buf[1] != PI_ICD_SYNC2) { rx_slide(rx); continue; }
        if (rx->len < PI_ICD_HDR_LEN) return false;      /* header incomplete */

        uint8_t len   = rx->buf[6];
        uint16_t need = (uint16_t)(PI_ICD_HDR_LEN + len + PI_ICD_CRC_LEN);
        if (rx->len < need) return false;                /* body incomplete   */

        uint16_t calc = pi_icd_crc16(rx->buf + 2, (size_t)(4 + 1 + len));
        uint16_t recv = pi_be_u16(rx->buf + PI_ICD_HDR_LEN + len);

        if (calc != recv) {
            /* Almost certainly a false sync inside a payload, not a bit error.
               Slide by one and keep hunting rather than discarding the frame
               that may be sitting right behind it. */
            rx->crc_errors++;
            rx_slide(rx);
            continue;
        }

        if (proto_ver)   *proto_ver   = rx->buf[2];
        if (type)        *type        = (pi_pkt_type_t)rx->buf[3];
        if (seq)         *seq         = pi_be_u16(rx->buf + 4);
        if (payload)     *payload     = rx->buf + PI_ICD_HDR_LEN;
        if (payload_len) *payload_len = len;

        rx->consume = need;   /* retired at the top of the next call */
        return true;
    }
}
