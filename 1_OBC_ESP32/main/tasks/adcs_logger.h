#ifndef ADCS_LOGGER_H
#define ADCS_LOGGER_H

#include <stdbool.h>
#include <stdint.h>

/* High-rate BNO055 logging for the ADCS experiments (TC 0x47 ADCS_LOG). */
#define ADCS_LOG_SD      0x01   /* /sdcard/ADCSnnn.CSV */
#define ADCS_LOG_CONSOLE 0x02   /* "A,<t_us>,<hex>" lines on the USB console */

void adcs_logger_init(void);
/* rate 1..200 Hz, duration 1..1800 s; rate 0 stops a running log. */
bool adcs_logger_start(uint16_t rate_hz, uint16_t duration_s, uint8_t flags);
void adcs_logger_stop(void);

#endif /* ADCS_LOGGER_H */
