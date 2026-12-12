#ifndef TC_BUILDER_H
#define TC_BUILDER_H

#include <Arduino.h>

void process_serial_input();
void obc_bridge_send(const uint8_t *data, size_t len);

#endif // TC_BUILDER_H
