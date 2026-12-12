#ifndef I2C0_SENSORS_TASK_H
#define I2C0_SENSORS_TASK_H

/**
 * @brief FreeRTOS task entry point for I2C0 sensors.
 *        Polls IMU, RTC, and power monitors, pushing data to telemetry_queue.
 */
void i2c0_sensors_task(void *pvParameters);

#include <stdbool.h>
#include <stdint.h>
/**
 * @brief TC SET_TM_RATE for the APIDs this task produces.
 *        0x200 (attitude) and 0x210 (raw sensors) share one sampling period, 50..10000 ms;
 *        EPS 0x100 and the sun sensor 0x220 stay at 1 s. Returns false for any other APID
 *        or an out-of-range period, so the ground gets an honest execution failure.
 */
bool i2c0_sensors_set_rate(uint16_t apid, uint16_t period_ms);
/** Commanded attitude/raw period (ms, default 1000). */
uint32_t i2c0_sensors_period_ms(void);

#endif // I2C0_SENSORS_TASK_H
