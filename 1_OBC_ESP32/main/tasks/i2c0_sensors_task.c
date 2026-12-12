#include "i2c0_sensors_task.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "queues.h"
#include "drivers/i2c_sensors.h"
#include "obc_mode.h"
#include "pus.h"
#include "esp_timer.h"
#include "obc_time.h"

static const char *TAG = "I2C0_TASK";

/*
 * FIX: The BNO055 / MPU9250 / HMC5883L (HW-123, usually a QMC5883L in
 * disguise) / BMP180 were never read — this task previously called only
 * the simulator. It now drives the real i2c_sensors layer on I2C0
 * (SDA=21, SCL=22 — see i2c_sensors.h to change) every cycle.
 *
 * Attitude source priority:
 *   1. BNO055 NDOF fusion quaternion (native q*16384 — passes through)
 *   2. MPU9250 accel + magnetometer tilt-compensated quaternion
 *   3. Identity quaternion + IMU-invalid flag (no fake data downlinked)
 *
 * OBC temperature: BMP180 -> BNO055 die temp -> 0.
 * eps_status low nibble carries the live sensor-presence bitmap so the
 * ground can see exactly which devices are answering on the bus.
 */

/* Roll/pitch from accel + yaw from tilt-compensated mag -> quaternion*16384 */
static bool accel_mag_to_quat(const imu_baro_reading_t *r,
                              int16_t *qw, int16_t *qx, int16_t *qy, int16_t *qz)
{
    float ax = r->accel_x, ay = r->accel_y, az = r->accel_z;
    float an = sqrtf(ax * ax + ay * ay + az * az);
    if (an < 1000.0f) return false;              /* free-fall / dead sensor */
    ax /= an; ay /= an; az /= an;

    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    float yaw = 0.0f;
    if (r->present & SENSOR_OK_MAG) {
        float mx = r->mag_x, my = r->mag_y, mz = r->mag_z;
        /* De-rotate the body field by roll, then pitch (ZYX: m_h = Ry(pitch) Rx(roll) m_b), leaving
           only the heading rotation. The previous form mixed the roll and pitch terms, so the heading
           was right only with the board level. Same expression as adcs_lib.mag_heading on the ground. */
        float mxc = mx * cosf(pitch) + my * sinf(roll) * sinf(pitch) + mz * cosf(roll) * sinf(pitch);
        float myc = my * cosf(roll) - mz * sinf(roll);
        yaw = atan2f(-myc, mxc);
    }

    float cr = cosf(roll * 0.5f),  sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f),   sy = sinf(yaw * 0.5f);

    *qw = (int16_t)((cr * cp * cy + sr * sp * sy) * 16384.0f);
    *qx = (int16_t)((sr * cp * cy - cr * sp * sy) * 16384.0f);
    *qy = (int16_t)((cr * sp * cy + sr * cp * sy) * 16384.0f);
    *qz = (int16_t)((cr * cp * sy - sr * sp * cy) * 16384.0f);
    return true;
}

/* ---------------- coarse sun vector ----------------
 *
 * GEOMETRY — CHANGE THIS IF THE DIODES ARE MOUNTED DIFFERENTLY.
 * Assumed: one photodiode per side face, 90 degrees apart, channel order
 *   ch0 = +X, ch1 = -X, ch2 = +Y, ch3 = -Y
 * Each diode has a roughly cosine response, so the difference between an
 * opposing pair is proportional to the sun's projection on that axis and the
 * common-mode (albedo, dark current) cancels. That cancellation is the whole
 * reason for using pairs rather than absolute readings.
 *
 * If the diodes are instead coplanar or in a tilted pyramid, only the raw
 * channels below are meaningful — the azimuth/elevation are not, and this
 * mapping must be reworked. The raw millivolts are downlinked either way.
 */
#define SUN_CH_XP 0
#define SUN_CH_XN 1
#define SUN_CH_YP 2
#define SUN_CH_YN 3

/* Below this, no diode is meaningfully lit and a bearing computed from noise
   would be worse than none: report eclipse and flag the vector invalid. */
#define SUN_ECLIPSE_MV 40

static void compute_sun_vector(const imu_baro_reading_t *r, sun_sensor_payload_t *o)
{
    memset(o, 0, sizeof(*o));
    for (int i = 0; i < 4; i++) o->ch_mv[i] = r->sun_mv[i];
    o->i2c_addr = r->sun_addr;
    if (r->sun_saturated) o->flags |= SUN_FLAG_SATURATED;

    if (r->sun_addr == 0) return;              /* no ADC: valid stays clear */

    int32_t total = (int32_t)r->sun_mv[0] + r->sun_mv[1] + r->sun_mv[2] + r->sun_mv[3];
    if (total < SUN_ECLIPSE_MV) {
        o->flags |= SUN_FLAG_ECLIPSE;
        return;
    }

    int32_t dx = (int32_t)r->sun_mv[SUN_CH_XP] - (int32_t)r->sun_mv[SUN_CH_XN];
    int32_t dy = (int32_t)r->sun_mv[SUN_CH_YP] - (int32_t)r->sun_mv[SUN_CH_YN];

    float az = atan2f((float)dy, (float)dx) * (180.0f / (float)M_PI);
    /* Elevation from how much of the total lands on the in-plane axes: a sun
       straight down the boresight lights all four roughly equally and the
       differences collapse toward zero. Coarse by construction. */
    float mag = sqrtf((float)(dx * dx + dy * dy));
    float el  = 90.0f - (mag / (float)total) * 90.0f;

    o->azimuth   = (int16_t)lroundf(az * 10.0f);
    o->elevation = (int16_t)lroundf(el * 10.0f);
    o->flags    |= SUN_FLAG_VALID;
}

/* SET_TM_RATE: attitude + raw sensor sampling period (ms). One full read of every sensor on the
   bus takes s_read_ms (measured), so the period is never set below what the bus can deliver. */
static volatile uint32_t s_fast_ms = 1000;
static volatile uint32_t s_read_ms = 0;

bool i2c0_sensors_set_rate(uint16_t apid, uint16_t period_ms)
{
    if ((apid != 0x200 && apid != 0x210) || period_ms < 50 || period_ms > 10000)
        return false;
    uint32_t floor_ms = s_read_ms + 10;
    s_fast_ms = period_ms < floor_ms ? floor_ms : period_ms;
    ESP_LOGI("I2C0_TASK", "attitude/raw sensor period -> %lu ms (asked %u, bus read takes %lu ms)",
             (unsigned long)s_fast_ms, period_ms, (unsigned long)s_read_ms);
    return true;
}

uint32_t i2c0_sensors_period_ms(void) { return s_fast_ms; }

void i2c0_sensors_task(void *pvParameters)
{
    ESP_LOGI(TAG, "I2C0 sensors task started (1 Hz, real hardware).");

    pus_event(PUS_SEV_INFO, PUS_EVT_BOOT, (uint16_t)obc_mode_get(), 0);
    bool bus_ok = i2c_sensors_init();
    if (!bus_ok)
        ESP_LOGW(TAG, "Continuing with empty sensor set — will retry hot-plug on each read.");

    imu_baro_reading_t reading;
    eps_health_payload_t eps;
    attitude_nav_payload_t att;
    telemetry_queue_item_t item;

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_slow = 0;

    while (1) {
        int64_t t_rd = esp_timer_get_time();
        i2c_sensors_read(&reading);
        uint32_t rd_ms = (uint32_t)((esp_timer_get_time() - t_rd) / 1000);
        s_read_ms = s_read_ms ? (s_read_ms * 7 + rd_ms) / 8 : rd_ms;
        /* EPS and the sun sensor keep their 1 s cadence whatever the attitude rate is */
        bool slow_due = (xTaskGetTickCount() - last_slow) >= pdMS_TO_TICKS(1000) - 1;
        if (slow_due) last_slow = xTaskGetTickCount();

        /* ---------- Attitude (APID 0x200 quaternion part) ---------- */
        memset(&att, 0, sizeof(att));
        bool imu_valid = false;

        if (reading.present & SENSOR_OK_BNO055) {
            att.quaternion_w = reading.quat_w;
            att.quaternion_x = reading.quat_x;
            att.quaternion_y = reading.quat_y;
            att.quaternion_z = reading.quat_z;
            imu_valid = true;
        } else if (reading.present & SENSOR_OK_MPU9250) {
            /* Don't take addresses of packed struct fields (GCC -Werror=
               address-of-packed-member on ESP-IDF v6) — use locals. */
            int16_t qw = 0, qx = 0, qy = 0, qz = 0;
            imu_valid = accel_mag_to_quat(&reading, &qw, &qx, &qy, &qz);
            att.quaternion_w = qw;
            att.quaternion_x = qx;
            att.quaternion_y = qy;
            att.quaternion_z = qz;
        }
        if (!imu_valid)
            att.quaternion_w = 16384;            /* identity, flagged invalid */

        item.type  = TELEM_TYPE_ATTITUDE_NAV;
        item.valid = imu_valid ? TM_VALID_IMU : 0;   /* GPS bits owned by gps path */
        item.data.att_nav = att;
        if (item.valid && xQueueSend(telemetry_queue, &item, pdMS_TO_TICKS(100)) != pdTRUE)
            ESP_LOGW(TAG, "Telemetry queue full (attitude dropped)");

        /* ---------- EPS / health (APID 0x100) ---------- */
        memset(&eps, 0, sizeof(eps));
        /* No EPS power monitors wired yet — rails report 0 until INA226s
           are installed. Temperature is real. */
        if (reading.present & SENSOR_OK_BMP180)
            eps.obc_temperature = reading.baro_temp_c_x100;
        else if (reading.present & SENSOR_OK_BNO055)
            eps.obc_temperature = (int16_t)reading.bno_temp_c * 100;

        /* eps_status: bits0-4 sensor bitmap, bits5-6 current OBC mode */
        /* eps_status: bits0-4 sensor bitmap, bits5-6 OBC mode,
           bit7 time-valid. The ground must be able to tell a real UTC stamp
           from uptime-since-boot; guessing is worse than saying so. */
        eps.eps_status = (reading.present & 0x1F) | obc_mode_status_bits()
                       | (obc_time_is_valid() ? 0x80 : 0x00);

        /* Autonomous safing. battery_voltage stays 0 until the INA226s are
           fitted, and obc_mode_check_battery() ignores 0, so this is inert
           until real hardware appears rather than mis-safing on a guess. */
        obc_mode_check_battery(eps.battery_voltage);

        item.type  = TELEM_TYPE_EPS;
        item.valid = 0;                          /* EPS copied wholesale */
        item.data.eps = eps;
        if (slow_due && xQueueSend(telemetry_queue, &item, pdMS_TO_TICKS(100)) != pdTRUE)
            ESP_LOGW(TAG, "Telemetry queue full (EPS dropped)");

        /* ---------- Raw per-sensor telemetry (APID 0x210) ---------- */
        sensor_raw_payload_t raw;
        memset(&raw, 0, sizeof(raw));
        raw.present      = reading.present;
        raw.bno_accel[0] = reading.bno_accel_x;
        raw.bno_accel[1] = reading.bno_accel_y;
        raw.bno_accel[2] = reading.bno_accel_z;
        raw.bno_gyro[0]  = reading.bno_gyro_x;
        raw.bno_gyro[1]  = reading.bno_gyro_y;
        raw.bno_gyro[2]  = reading.bno_gyro_z;
        raw.bno_mag[0]   = reading.bno_mag_x;
        raw.bno_mag[1]   = reading.bno_mag_y;
        raw.bno_mag[2]   = reading.bno_mag_z;
        raw.mpu_accel[0] = reading.accel_x;
        raw.mpu_accel[1] = reading.accel_y;
        raw.mpu_accel[2] = reading.accel_z;
        raw.mpu_gyro[0]  = reading.gyro_x;
        raw.mpu_gyro[1]  = reading.gyro_y;
        raw.mpu_gyro[2]  = reading.gyro_z;

        /* Slot identity, so the ground names the actual chip instead of
           reporting every IMU as the same part. */
        raw.imu_addr[0]   = reading.imu_addr[0];
        raw.imu_addr[1]   = reading.imu_addr[1];
        raw.imu_who[0]    = reading.imu_who[0];
        raw.imu_who[1]    = reading.imu_who[1];
        raw.imu2_accel[0] = reading.accel2_x;
        raw.imu2_accel[1] = reading.accel2_y;
        raw.imu2_accel[2] = reading.accel2_z;
        raw.imu2_gyro[0]  = reading.gyro2_x;
        raw.imu2_gyro[1]  = reading.gyro2_y;
        raw.imu2_gyro[2]  = reading.gyro2_z;
        raw.mag[0]       = reading.mag_x;
        raw.mag[1]       = reading.mag_y;
        raw.mag[2]       = reading.mag_z;
        raw.bmp_temp     = reading.baro_temp_c_x100;
        raw.bmp_pressure = reading.baro_pressure_pa;
        raw.bno_mag_age_s = reading.bno_mag_age_s;
        raw.bno_count     = reading.bno_count;

        /* ---------- Coarse sun sensor (APID 0x220) ---------- */
        sun_sensor_payload_t sun;
        compute_sun_vector(&reading, &sun);
        item.type  = TELEM_TYPE_SUN;
        item.valid = 0;
        item.data.sun = sun;
        if (slow_due && xQueueSend(telemetry_queue, &item, pdMS_TO_TICKS(100)) != pdTRUE)
            ESP_LOGW(TAG, "Telemetry queue full (sun sensor dropped)");

        item.type  = TELEM_TYPE_SENSOR_RAW;
        item.valid = 0;
        item.data.sensor_raw = raw;
        if (xQueueSend(telemetry_queue, &item, pdMS_TO_TICKS(100)) != pdTRUE)
            ESP_LOGW(TAG, "Telemetry queue full (sensor raw dropped)");

        ESP_LOGD(TAG, "present=0x%02X q=[%d %d %d %d] T=%d.%02dC P=%ldPa",
                 reading.present, att.quaternion_w, att.quaternion_x,
                 att.quaternion_y, att.quaternion_z,
                 eps.obc_temperature / 100, abs(eps.obc_temperature % 100),
                 (long)reading.baro_pressure_pa);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(s_fast_ms));
    }
}
