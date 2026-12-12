#ifndef QUEUES_H
#define QUEUES_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "telemetry_data.h"

// Max size of a serialized CCSDS packet (Primary Hdr 6B + Sec Hdr 6B + Payload + 2B CRC)
#define MAX_CCSDS_PACKET_SIZE   128

// Queue Item definition for LoRa TX
typedef struct {
    uint8_t data[MAX_CCSDS_PACKET_SIZE];
    uint8_t size;
} lora_tx_item_t;

/* SD archive item. No APID/timestamp fields: the serialized CCSDS packet
   already carries both in its primary and secondary headers. */
typedef struct {
    uint8_t data[MAX_CCSDS_PACKET_SIZE];
    uint8_t size;
} sd_write_item_t;

// Queue Handles (initialized in main)
extern QueueHandle_t telemetry_queue;
extern QueueHandle_t lora_tx_queue;
extern QueueHandle_t sd_write_queue;

#endif // QUEUES_H
