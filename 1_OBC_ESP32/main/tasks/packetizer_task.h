#ifndef PACKETIZER_TASK_H
#define PACKETIZER_TASK_H

#include <stdint.h>

void packetizer_task(void *pvParameters);
void packetizer_set_epoch(uint32_t utc_seconds);

#include "ccsds_packet.h"
/* Latest merged telemetry state, copied atomically (any pointer may be NULL). */
void packetizer_get_snapshot(eps_health_payload_t *eps, attitude_nav_payload_t *att,
                             payload_data_payload_t *pay, sensor_raw_payload_t *raw);

#endif // PACKETIZER_TASK_H
