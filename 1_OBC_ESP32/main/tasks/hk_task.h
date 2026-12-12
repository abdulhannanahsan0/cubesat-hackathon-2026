#ifndef HK_TASK_H
#define HK_TASK_H

#include <stdint.h>

/* Task 5 housekeeping service (PUS service 3, APID 0x120). */
void hk_task(void *arg);

/* Route a service-3 telecommand to the HK task (called from the Heltec link). */
void hk_task_submit_tc(uint8_t subtype, const uint8_t *data, uint16_t len);

#endif /* HK_TASK_H */
