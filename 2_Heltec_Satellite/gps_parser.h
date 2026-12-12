#ifndef GPS_PARSER_H
#define GPS_PARSER_H

#include <Arduino.h>
#include "ccsds_packet.h"

void gps_init();
void gps_update();
bool gps_get_payload(gps_position_payload_t* payload);
uint8_t gps_get_live_sats(void);   // current satellite count, even before a fix

uint8_t gps_get_sats_in_view(void);

#endif // GPS_PARSER_H
