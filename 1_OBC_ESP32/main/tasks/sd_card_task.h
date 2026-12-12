#ifndef SD_CARD_TASK_H
#define SD_CARD_TASK_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* SPI MicroSD archive.
 *
 * The OBC's authoritative record of every CCSDS packet it emits. The Pi 5
 * keeps a second copy (rpi5_archive_packet) as redundancy, and remains the
 * sole store for science products (images, SigMF I/Q, thermal grids) which
 * never transit the OBC.
 *
 * WIRING — Catalex-style "MicroSD Card Adapter" on the shared SPI2 bus:
 *   CS   -> GPIO27   (NOT GPIO15: that is the MTDO strapping pin)
 *   SCK  -> GPIO18   MOSI -> GPIO23   MISO -> GPIO19
 *   VCC  -> 5V       (module has an AMS1117-3.3 LDO; 3.3V in leaves the
 *                     card at ~2.3-2.6V, under its 2.7V minimum. To run
 *                     off 3.3V, feed the LDO's OUTPUT pad directly.)
 *   GND  -> GND      common with ESP32, Pi 5 and Heltec
 *   Fit a 10k pull-up CS->3V3 so the line idles deasserted during boot.
 */

void sd_card_task(void *pvParameters);

/* Queue one packet for archiving. Never blocks: if the queue is full the
   packet is dropped and counted, so a stalled card cannot back-pressure
   the packetizer or the LoRa downlink. Safe before the task has mounted. */
void sd_archive_packet(const uint8_t *pkt, size_t len);

/* Archive health, for housekeeping telemetry. */
typedef struct {
    bool     mounted;
    uint32_t packets_written;
    uint32_t write_errors;
    uint32_t packets_dropped;   /* queue full */
    uint32_t free_mb;
    uint16_t file_index;        /* current TLMnnnn.BIN */
} sd_status_t;

void sd_get_status(sd_status_t *out);

#endif // SD_CARD_TASK_H
