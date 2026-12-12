#ifndef PAYLOAD_CHAIN_H
#define PAYLOAD_CHAIN_H

#include <stdint.h>
#include <stdbool.h>
#include "ccsds_packet.h"

/*
 * Task 3 — the payload chain (time-tagged imaging + RF channel hand-over).
 *
 *  1. Ground uplinks TC 0x54 SCHEDULE_IMAGING <delay_s> <mode> <duration_s>
 *     over ESP-NOW.
 *  2. At T+delay the OBC freezes an ADCS snapshot (quaternion, Euler, body
 *     rates, OBC time) and commands the Pi 5 to capture, passing the snapshot
 *     in the command so it is stored with the image.
 *  3. The Pi stores the product on its own SD card, then asks the OBC for the
 *     channel (ICD CHANNEL_REQ).
 *  4. EXCLUSIVE policy: the OBC announces the hand-over (S5 event), flushes
 *     what is queued, tells the Heltec to stop radiating (APID 0x7F0) and
 *     buffers all further TM onboard; then GRANTs. SHARED policy: GRANT at
 *     once, TM keeps flowing (bonus mode, needs ESP-NOW on another channel).
 *  5. The Pi sends the image / streams video to the ground over Wi-Fi. While
 *     it holds the channel the OBC streams ADCS to it at 5 Hz, so attitude
 *     reaches the ground inside the payload stream as well.
 *  6. Pi sends CHANNEL_RELEASE (or the grant times out): the OBC tells the
 *     Heltec to resume, replays the buffered TM and reports the hand-back.
 */

typedef struct {
    uint32_t t_s;          /* OBC UTC seconds (or uptime if never synced) */
    uint16_t t_ms;
    int16_t  q[4];         /* w,x,y,z * 16384 */
    int16_t  rpy_cdeg[3];  /* roll, pitch, yaw in 0.01 deg */
    int16_t  gyro[3];      /* body rates, 1/16 deg/s */
    uint8_t  valid;        /* bit0 attitude, bit1 rates, bit2 time synced */
} adcs_snapshot_t;

#define ADCS_VALID_ATT   (1u << 0)
#define ADCS_VALID_RATES (1u << 1)
#define ADCS_VALID_TIME  (1u << 2)

typedef enum { CHANNEL_EXCLUSIVE = 0, CHANNEL_SHARED = 1 } channel_policy_t;

void payload_chain_init(void);

/* Producers (packetizer task) */
void payload_chain_note_attitude(const attitude_nav_payload_t *att, bool valid);
void payload_chain_note_raw(const sensor_raw_payload_t *raw);
void payload_chain_get_snapshot(adcs_snapshot_t *out);

/* Telecommands. Return false (and emit the reason) if refused. */
bool payload_chain_schedule(uint16_t delay_s, uint8_t mode, uint16_t duration_s);
void payload_chain_set_policy(channel_policy_t p);

/* From the Pi link */
void payload_chain_on_channel_request(uint8_t kind, uint32_t bytes, uint16_t est_s);
void payload_chain_on_channel_release(uint8_t result, uint32_t bytes);

/* Heltec link task: hand-over handshake */
typedef enum { LINK_RUN = 0, LINK_PAUSE_REQ, LINK_PAUSED, LINK_RESUME_REQ } link_gate_t;
link_gate_t payload_chain_link_gate(void);
void payload_chain_link_paused(void);                 /* LINK_PAUSE_REQ done   */
void payload_chain_link_resumed(uint16_t replayed);   /* LINK_RESUME_REQ done  */

#endif /* PAYLOAD_CHAIN_H */
