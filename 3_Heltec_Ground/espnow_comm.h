#ifndef ESPNOW_COMM_H
#define ESPNOW_COMM_H

#include <Arduino.h>

/* Ground end of the ESP-NOW TM/TC link (replaces the SX1262 LoRa driver).
   Frame format is identical to the satellite's espnow_comm.h:
     [ 'C' ][ 'S' ][ NET_ID ][ SEQ ][ CCSDS packet ... ]  <= 250 bytes */

void link_init();
void link_loop();
void link_transmit_packet(const uint8_t *data, size_t length);
void link_print_status_json();
bool link_peer_known();

#endif // ESPNOW_COMM_H
