#ifndef OBC_LINK_H
#define OBC_LINK_H

#include <Arduino.h>

void obc_link_init();
void obc_link_update();
void obc_send_packet(const uint8_t* data, size_t length);

#endif // OBC_LINK_H
