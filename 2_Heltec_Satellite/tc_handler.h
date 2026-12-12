#ifndef TC_HANDLER_H
#define TC_HANDLER_H

#include <Arduino.h>

void handle_tc_packet(const uint8_t* data, size_t length);
void send_tc_ack(uint8_t cmd_id, uint8_t status, uint16_t echo_id);

// Implemented in the main sketch — builds & queues an HK packet immediately
void request_hk_packet();

#endif // TC_HANDLER_H
