#ifndef HELTEC_LINK_TASK_H
#define HELTEC_LINK_TASK_H

#include <stdint.h>

void heltec_link_task(void *pvParameters);
/* Telecommands accepted and TM packets handed to the Heltec since boot. */
void heltec_link_counters(uint16_t *tc_count, uint16_t *tx_count);

#endif // HELTEC_LINK_TASK_H
