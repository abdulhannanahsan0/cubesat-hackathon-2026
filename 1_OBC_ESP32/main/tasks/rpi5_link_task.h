#ifndef RPI5_LINK_TASK_H
#define RPI5_LINK_TASK_H

#include <stdint.h>

void rpi5_link_task(void *pvParameters);
void rpi5_send_control(uint8_t action);
/* Send one CMD_REQUEST using Artas's action vocabulary. */
void rpi5_send_action(const char *action, const char *args);

void rpi5_send_cmd(const char *line);
void rpi5_archive_packet(const uint8_t *pkt, size_t len);
/* Send any ICD frame (channel grant, ADCS update). */
void rpi5_send_frame(uint8_t type, const uint8_t *payload, uint8_t len);

#endif // RPI5_LINK_TASK_H
