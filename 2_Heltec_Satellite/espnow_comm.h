#ifndef ESPNOW_COMM_H
#define ESPNOW_COMM_H

#include <Arduino.h>

/* Space-ground TM/TC link over ESP-NOW (replaces the SX1262 LoRa driver).
 *
 * Each ESP-NOW frame carries exactly one CCSDS packet behind a 4-byte link
 * header, so everything above this file (packetizer, PUS, ground decoder)
 * is unchanged:
 *
 *   [ 'C' ][ 'S' ][ NET_ID ][ FLAGS ][ CCSDS packet ... ]   <= 250 bytes
 *
 * The magic + network id keep other ESP-NOW devices on the same channel
 * (other teams' tabletop sats) from injecting frames. The far end's MAC is
 * learned from the first valid frame and the link then runs unicast, which
 * buys MAC-layer ACK + retries; until then frames go to broadcast.
 */

void link_init();
void link_update();
void link_queue_tx(const uint8_t* data, size_t length);
bool link_tx_idle();
uint8_t link_queue_depth();
bool link_is_ok();
bool link_peer_known();

void link_set_tx_enabled(bool en);   /* TC 0x45 TX inhibit */
bool link_tx_is_enabled(void);

/* Payload-chain channel hand-over: while suspended nothing is radiated on
   ESP-NOW (RX stays live so the satellite remains commandable); queued
   frames are kept and go out on resume. Driven by the OBC via APID 0x7F0. */
void link_set_suspended(bool s);
bool link_is_suspended(void);

uint16_t link_tx_failures(void);

#endif // ESPNOW_COMM_H
