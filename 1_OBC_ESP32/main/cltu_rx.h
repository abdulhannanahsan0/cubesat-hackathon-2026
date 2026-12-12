#ifndef CLTU_RX_H
#define CLTU_RX_H
/* CCSDS TC CLTU decoder (CCSDS 231.0-B-4 + 232.0-B-4), the spacecraft side of the Task 4 generator:
   start EB 90 -> BCH(63,56) codeblocks with single-error correction -> TC de-randomizer ->
   TC Transfer Frame (version, SCID, length, FECF) -> segment header -> the PUS telecommand packet. */
#include <stdint.h>
#include <stddef.h>

#define OBC_SCID 0x123            /* spacecraft ID the ground must address (same as the GS / Task 4 default) */

typedef struct {
    uint16_t scid;
    uint8_t  vcid, fsn, bypass, ctrl;
    uint8_t  corrected;           /* codeblocks with one bit corrected */
    uint8_t  codeblocks;
} cltu_info_t;

enum { CLTU_OK = 0, CLTU_ERR_START = 1, CLTU_ERR_BCH = 2, CLTU_ERR_TAIL = 3, CLTU_ERR_LENGTH = 4,
       CLTU_ERR_VERSION = 5, CLTU_ERR_SCID = 6, CLTU_ERR_FECF = 7, CLTU_ERR_SEGMENT = 8 };

/* Decodes one CLTU. On CLTU_OK, pkt[0..*pkt_len) holds the PUS TC packet. */
int cltu_decode(const uint8_t *cltu, size_t n, uint8_t *pkt, size_t pkt_max, size_t *pkt_len, cltu_info_t *info);
const char *cltu_err_name(int code);

#endif
