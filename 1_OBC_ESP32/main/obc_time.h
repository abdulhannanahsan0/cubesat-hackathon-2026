#ifndef OBC_TIME_H
#define OBC_TIME_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Spacecraft time, backed by the ESP32's RTC.
 *
 * The old scheme kept a plain `epoch_offset_s` in DRAM and added it to
 * xTaskGetTickCount(). Two problems with that:
 *
 *   1. It was lost on every reset. After a reboot the OBC silently went back
 *      to timestamping from zero, so archived telemetry from before and after
 *      a reset could not be placed on the same timeline.
 *   2. The FreeRTOS tick counter is not a clock. It is driven by the CPU
 *      timer, drifts against real time, and wraps after ~49 days at 1 ms.
 *
 * The ESP32 has a real RTC that keeps running across a software reset
 * (esp_restart) and across deep sleep, and ESP-IDF backs settimeofday() /
 * gettimeofday() with it. So we set the system clock once on TC_TIME_SYNC
 * and read real UTC from then on — it survives reboots for free.
 *
 * A magic word in RTC slow memory records that time was actually set, so the
 * ground can tell "this timestamp is real UTC" from "this is uptime since a
 * cold boot". That distinction matters when correlating a downlink with a
 * ground observation, and guessing it is worse than admitting it.
 *
 * NOT preserved across a full power cycle — RTC RAM needs the rail. If you
 * want time across power loss you need a DS3231 or similar with a coin cell,
 * and note its I2C address (0x68) collides with the MPU9250 on I2C0. Strap
 * the MPU's AD0 pin high to move it to 0x69, or bring up a second bus on
 * the spare GPIO32/33 (freed when the I2C1 thermal bus was removed).
 */

void     obc_time_init(void);                  /* call early in app_main */
void     obc_time_set_utc(uint32_t utc_seconds);
uint32_t obc_time_now_s(void);
void     obc_time_now(uint32_t *seconds, uint16_t *millis);
bool     obc_time_is_valid(void);              /* true once synced */
uint32_t obc_time_uptime_s(void);              /* always monotonic */
uint32_t obc_time_boot_count(void);

#endif /* OBC_TIME_H */
