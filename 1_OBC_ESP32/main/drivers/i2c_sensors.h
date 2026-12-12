#ifndef I2C_SENSORS_H
#define I2C_SENSORS_H

/*
 * Real I2C sensor drivers for the OBC — replaces sensors_mock entirely.
 *
 * Bus I2C0 (SDA=GPIO21, SCL=GPIO22 by default, see below):
 *   - BNO055    @ 0x28  (9-DoF fusion IMU  -> quaternions, chip temp)
 *   - MPU9250   @ 0x68  (raw accel/gyro    -> health check + backup rates)
 *   - HMC5883L  @ 0x1E  (magnetometer)  — auto-detected
 *   - QMC5883L  @ 0x0D  (magnetometer)  — most "HMC5883L / GY-273" breakout
 *                                          boards actually ship this chip
 *   - BMP180    @ 0x77  (baro: pressure + temperature)
 *
 * All reads are real bus transactions. If a device is absent or NAKs,
 * its fields are reported as 0 and its presence bit is cleared in the
 * status bitmap. Nothing is simulated.
 */

#include <stdint.h>
#include <stdbool.h>

/* ---- I2C0 pin map (change here if wired differently) ---- */
#define I2C0_SDA_GPIO   21
#define I2C0_SCL_GPIO   22
/* 100 kHz, not 400 kHz. The BNO055 clock-stretches SCL while it services a
   register access, and the ESP32's SCL-timeout defaults to 10 bus cycles —
   25 us at 400 kHz, 100 us at 100 kHz. Halving the clock buys headroom on
   top of the explicit i2c_set_timeout() widening done in bus_init(), and
   four devices on dupont wiring make 400 kHz edges marginal anyway.
   Nothing on this bus is sampled faster than 1 Hz, so it costs nothing. */
#define I2C0_FREQ_HZ    100000

/* Sensor-presence bitmap (reported in eps_status field of APID 0x100) */
#define SENSOR_OK_BNO055   (1u << 0)
#define SENSOR_OK_BMP180   (1u << 1)
#define SENSOR_OK_MPU9250  (1u << 2)
#define SENSOR_OK_MAG      (1u << 3)   /* HMC5883L or QMC5883L */
#define SENSOR_OK_MLX90640 (1u << 4)   /* RESERVED — always 0. The thermal
                                          camera lives on the Pi 5 payload,
                                          not on an OBC I2C bus. Bit kept so
                                          APID 0x100 keeps its wire format. */
#define SENSOR_MAG_IS_QMC  (1u << 5)   /* mag chip: 1=QMC5883L, 0=HMC5883L */
#define SENSOR_HEADING_ABS (1u << 6)   /* yaw is magnetometer-referenced      */
/* INTERNAL ONLY — deliberately above bit 7 so it never reaches the wire.
   The downlinked `present` byte is full: bits 0-4 are re-masked into
   eps_status on APID 0x100, bit 5 is SENSOR_MAG_IS_QMC and bit 6 is
   SENSOR_HEADING_ABS. A second IMU therefore announces itself on the wire
   through imu_addr[1] being non-zero, not through a presence bit. */
#define SENSOR_OK_IMU2     (1u << 8)

#define SENSOR_OK_ADS1115  (1u << 7)   /* sun-sensor ADC. Bit 7 is the only
                                          free bit: bits 0-4 are re-masked
                                          into eps_status on APID 0x100
                                          (present & 0x1F) and cannot move. */

/* ---- ADS1115 coarse sun sensor -------------------------------------------
   Four photodiodes, each loaded by a 9.1 kOhm resistor to ground, read as
   four single-ended channels. The photocurrent develops a voltage across the
   load (V = Iph * R), so each channel is a monotonic measure of the light
   falling on that diode.
   Address is auto-scanned: the ADDR pin selects one of four, and nothing
   else on this bus uses 0x48-0x4B. */
#define ADS1115_ADDR_LO    0x48
#define ADS1115_ADDR_HI    0x4B
#define ADS1115_CH_COUNT   4

typedef struct {
    /* BNO055 fusion output. Raw register units are already q * 2^14,
       which matches the CCSDS payload scaling exactly. */
    int16_t quat_w, quat_x, quat_y, quat_z;
    int8_t  bno_temp_c;

    /* BNO055 raw triaxial (native units):
       accel 1 LSB = 1 cm/s^2, gyro 1 LSB = 1/16 dps, mag 1 LSB = 1/16 uT */
    int16_t bno_accel_x, bno_accel_y, bno_accel_z;
    int16_t bno_gyro_x,  bno_gyro_y,  bno_gyro_z;
    int16_t bno_mag_x,   bno_mag_y,   bno_mag_z;
    /* Seconds since that magnetometer reading was taken. Non-zero because no
       fusion mode on this part exposes raw MAG_DATA; see the AMG sampler. */
    uint16_t bno_mag_age_s;
    uint8_t  bno_count;          /* BNO055s averaged into the bno_* fields (0, 1 or 2) */

    /* Primary IMU raw (slot 0, address 0x68) */
    int16_t accel_x, accel_y, accel_z;   /* LSB, ±2g full scale        */
    int16_t gyro_x,  gyro_y,  gyro_z;    /* LSB, ±250 dps full scale   */

    /* Second IMU raw (slot 1, address 0x69). Zero when only one is fitted. */
    int16_t accel2_x, accel2_y, accel2_z;
    int16_t gyro2_x,  gyro2_y,  gyro2_z;

    /* Which part is in each slot, so the ground names the chip rather than
       guessing. addr 0 = slot empty; who is the raw WHO_AM_I register:
       0x68 MPU6050 (HW-123), 0x70 MPU6500, 0x60 clone, 0x71/0x73 MPU925x. */
    uint8_t imu_addr[2];
    uint8_t imu_who[2];

    /* Magnetometer raw */
    int16_t mag_x, mag_y, mag_z;

    /* BMP180 compensated values */
    int32_t baro_pressure_pa;            /* Pa                          */
    int16_t baro_temp_c_x100;            /* deg C * 100                 */

    /* Coarse sun sensor: four photodiode channels, millivolts at the ADC. */
    uint16_t sun_mv[ADS1115_CH_COUNT];
    uint8_t  sun_addr;                   /* 0 if absent, else 0x48-0x4B */
    uint8_t  sun_saturated;              /* any channel at full scale    */

    uint8_t present;                     /* SENSOR_OK_* bitmap          */
} imu_baro_reading_t;

/* Initialise I2C0 master + probe/configure all sensors.
   Safe to call once from the sensors task before its loop. */
bool i2c_sensors_init(void);

/* BNO055 registers 0x08..0x35 in one burst (46 bytes, LSB-first):
   ACC 0-5, MAG 6-11, GYR 12-17, EUL 18-23, QUA 24-31, LIA 32-37,
   GRV 38-43, TEMP 44, CALIB_STAT 45. False if the BNO055 is absent. */
#define BNO055_BLOCK_LEN 46
bool i2c_sensors_bno_read_block(uint8_t out[BNO055_BLOCK_LEN]);
/** True once the external magnetometer's hard-iron offsets are known (rotate the craft to get there). */
bool i2c_sensors_mag_calibrated(void);

/* Perform one full read cycle of every present sensor.
   Absent sensors leave zeros and a cleared presence bit. */
void i2c_sensors_read(imu_baro_reading_t *out);

/* Force a re-init of the sensors named in the bitmap (SENSOR_OK_* bits) on
   the next read cycle. Backs telecommand 0x44 SENSOR_RESET. */
void i2c_sensors_force_reinit(uint16_t sensor_bitmap);

/* Ask for a fresh magnetometer reading. Briefly drops fusion (~600 ms). */
void i2c_sensors_request_mag_sample(void);

#endif /* I2C_SENSORS_H */
