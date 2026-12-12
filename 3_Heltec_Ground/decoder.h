#ifndef DECODER_H
#define DECODER_H

#include <Arduino.h>

void decode_telemetry(const uint8_t *packet, size_t length, float rssi, float snr);

#endif // DECODER_H
