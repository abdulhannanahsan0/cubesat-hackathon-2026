#include "cltu_rx.h"
#include <string.h>
#include <stdbool.h>

static uint16_t crc16(const uint8_t *d, size_t n)
{
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

/* BCH(63,56), g(x) = x^7 + x^6 + x^2 + 1: remainder of the 56 information bits */
static uint8_t bch_rem(const uint8_t *info)
{
    uint8_t r = 0;
    for (int k = 0; k < 7; k++)
        for (int i = 7; i >= 0; i--) {
            uint8_t fb = ((r >> 6) & 1) ^ ((info[k] >> i) & 1);
            r = (r << 1) & 0x7F;
            if (fb) r ^= 0x45;
        }
    return r;
}

/* syndrome = what the parity should be (inverted remainder) XOR what arrived, 7 bits */
static uint8_t syndrome(const uint8_t *cb) { return (uint8_t)((((~bch_rem(cb)) & 0x7F) ^ (cb[7] >> 1)) & 0x7F); }

/* syndrome -> erroneous bit position 0..62, built once by flipping each bit of a valid codeblock */
static int8_t s_syn_pos[128];
static bool s_syn_ready = false;
static void syn_init(void)
{
    memset(s_syn_pos, -1, sizeof s_syn_pos);
    uint8_t z[8] = {0};
    z[7] = (uint8_t)(((~bch_rem(z)) & 0x7F) << 1);
    for (int k = 0; k < 63; k++) {
        uint8_t c[8];
        memcpy(c, z, 8);
        c[k >> 3] ^= (uint8_t)(0x80 >> (k & 7));
        s_syn_pos[syndrome(c)] = (int8_t)k;
    }
    s_syn_ready = true;
}

/* CCSDS TC pseudo-randomizer h(x) = x^8+x^6+x^4+x^3+x^2+x+1, all ones at the start: FF 39 9E 5A 68 ... */
static void derandomize(uint8_t *d, size_t n)
{
    uint8_t reg = 0xFF;
    for (size_t i = 0; i < n; i++) {
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) {
            uint8_t out = (reg >> 7) & 1;
            uint8_t fb = ((reg >> 1) ^ (reg >> 3) ^ (reg >> 4) ^ (reg >> 5) ^ (reg >> 6) ^ (reg >> 7)) & 1;
            reg = (uint8_t)((reg << 1) | fb);
            v = (uint8_t)((v << 1) | out);
        }
        d[i] ^= v;
    }
}

static const uint8_t TAIL[8] = { 0xC5, 0xC5, 0xC5, 0xC5, 0xC5, 0xC5, 0xC5, 0x79 };

int cltu_decode(const uint8_t *cltu, size_t n, uint8_t *pkt, size_t pkt_max, size_t *pkt_len, cltu_info_t *info)
{
    uint8_t data[7 * 40];                       /* up to 40 codeblocks = 280-byte frames, ample for our TCs */
    size_t dn = 0;
    memset(info, 0, sizeof *info);
    if (!s_syn_ready) syn_init();
    if (n < 2 + 8 + 8 || cltu[0] != 0xEB || cltu[1] != 0x90) return CLTU_ERR_START;
    size_t i = 2;
    for (;; i += 8) {
        if (i + 8 > n) return CLTU_ERR_TAIL;
        if (memcmp(cltu + i, TAIL, 8) == 0) break;
        uint8_t cb[8];
        memcpy(cb, cltu + i, 8);
        uint8_t s = syndrome(cb);
        if (s) {
            int8_t k = s_syn_pos[s];
            if (k < 0) return CLTU_ERR_BCH;      /* more than one error: the codeblock cannot be trusted */
            cb[k >> 3] ^= (uint8_t)(0x80 >> (k & 7));
            info->corrected++;
        }
        if (dn + 7 > sizeof data) return CLTU_ERR_LENGTH;
        memcpy(data + dn, cb, 7);
        dn += 7;
        info->codeblocks++;
    }
    derandomize(data, dn);
    if (dn < 5) return CLTU_ERR_LENGTH;
    if ((data[0] >> 6) != 0) return CLTU_ERR_VERSION;
    size_t flen = (size_t)(((data[2] & 0x03) << 8) | data[3]) + 1;
    if (flen > dn || flen < 5 + 1 + 2 + 2) return CLTU_ERR_LENGTH;
    info->bypass = (data[0] >> 5) & 1;
    info->ctrl   = (data[0] >> 4) & 1;
    info->scid   = (uint16_t)(((data[0] & 0x03) << 8) | data[1]);
    info->vcid   = data[2] >> 2;
    info->fsn    = data[4];
    if (info->scid != OBC_SCID) return CLTU_ERR_SCID;
    if (crc16(data, flen - 2) != (uint16_t)((data[flen - 2] << 8) | data[flen - 1])) return CLTU_ERR_FECF;
    if ((data[5] >> 6) != 3) return CLTU_ERR_SEGMENT;   /* segment header: unsegmented packet only */
    size_t plen = flen - 6 - 2;
    if (plen > pkt_max) return CLTU_ERR_LENGTH;
    memcpy(pkt, data + 6, plen);
    *pkt_len = plen;
    return CLTU_OK;
}

const char *cltu_err_name(int code)
{
    static const char *n[] = { "OK", "no EB90 start", "uncorrectable BCH codeblock", "no tail sequence",
                               "bad length", "bad frame version", "wrong spacecraft ID", "FECF (CRC) mismatch",
                               "segmented packet not supported" };
    return (code >= 0 && code <= 8) ? n[code] : "?";
}
