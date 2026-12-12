#include "i2c_sensors.h"
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "pus.h"

static const char *TAG = "I2C_SENSORS";

/* ---------------- Addresses & registers ---------------- */
/* The flight stack carries TWO BNO055s (ADR low = 0x28, ADR high = 0x29), read in turn and
   averaged. The single-device code below always works on "the current one": BNO055_ADDR and the
   s_bno_* state are swapped per device by bno_select(). Averaging assumes both are mounted with
   the same axis orientation (use AXIS_MAP to make them agree if not). */
#define BNO_MAX 2
static const uint8_t s_bno_addrs[BNO_MAX] = { 0x28, 0x29 };
static uint8_t s_bno_addr = 0x28;
#define BNO055_ADDR          s_bno_addr
#define BNO055_REG_CHIP_ID   0x00   /* expect 0xA0 */
#define BNO055_REG_QUAT_W_L  0x20   /* 8 bytes: w,x,y,z LSB-first */
#define BNO055_REG_ACC_X_L   0x08   /* 6 bytes accel, LSB-first */
#define BNO055_REG_MAG_X_L   0x0E   /* 6 bytes mag,   LSB-first */
#define BNO055_REG_GYR_X_L   0x14   /* 6 bytes gyro,  LSB-first */
#define BNO055_REG_TEMP      0x34
#define BNO055_REG_PAGE_ID   0x07   /* must be 0 to see CHIP_ID + data regs */
#define BNO055_REG_CALIB_ST  0x35   /* [7:6]sys [5:4]gyr [3:2]acc [1:0]mag  */
#define BNO055_REG_ST_RESULT 0x36   /* b0 acc, b1 mag, b2 gyr, b3 mcu       */
#define BNO055_REG_SYS_STATUS 0x39
#define BNO055_REG_SYS_ERR   0x3A
#define BNO055_P1_MAG_CONFIG 0x09   /* PAGE 1: [6:5]power [4:3]mode [2:0]rate */
#define BNO055_REG_AXIS_MAP  0x41   /* default 0x24 */
#define BNO055_REG_AXIS_SIGN 0x42   /* default 0x00 */
#define BNO055_REG_UNIT_SEL  0x3B
#define BNO055_REG_OPR_MODE  0x3D
#define BNO055_REG_PWR_MODE  0x3E
#define BNO055_REG_SYS_TRIG  0x3F
#define BNO055_MODE_CONFIG   0x00
#define BNO055_MODE_NDOF     0x0C
#define BNO055_MODE_IMU      0x08   /* accel+gyro fusion, relative yaw    */
#define BNO055_MODE_COMPASS  0x09   /* accel+mag fusion, ABSOLUTE heading  */
#define BNO055_MODE_M4G      0x0A   /* accel+gyro+mag, relative heading    */
#define BNO055_MODE_NDOF_FMC 0x0B   /* 9-DoF, fast mag calibration off     */
#define BNO055_MODE_AMG      0x07   /* raw accel+mag+gyro, no fusion       */

#define MPU_ADDR_AD0_LOW     0x68   /* both parts default here   */
#define MPU_ADDR_AD0_HIGH    0x69   /* AD0 strapped high         */
#define MPU9250_ADDR         MPU_ADDR_AD0_LOW
#define MPU_REG_WHO_AM_I     0x75   /* 0x71 (9250) / 0x73 (9255) / 0x70 (6500) */
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_ACCEL_XOUT_H 0x3B   /* 14 bytes: accel(6) temp(2) gyro(6) */
#define MPU_REG_INT_PIN_CFG  0x37   /* bit1 = BYPASS_EN  */
#define MPU_REG_USER_CTRL    0x6A   /* bit5 = I2C_MST_EN */

#define HMC5883L_ADDR        0x1E
#define HMC_REG_CFG_A        0x00
#define HMC_REG_MODE         0x02
#define HMC_REG_DATA_X_H     0x03
#define HMC_REG_ID_A         0x0A   /* 'H','4','3' */

#define QMC5883L_ADDR        0x0D
#define QMC5883P_ADDR        0x2C
#define QMC_REG_DATA_X_L     0x00
#define QMC_REG_CTRL1        0x09
#define QMC_REG_SET_RESET    0x0B
#define QMC_REG_CHIP_ID      0x0D   /* 0xFF */

#define BMP180_ADDR          0x77
#define BMP_REG_CAL_START    0xAA   /* 22 bytes of calibration EEPROM */
#define BMP_REG_CHIP_ID      0xD0   /* 0x55 */
#define BMP_REG_CTRL         0xF4
#define BMP_REG_OUT_MSB      0xF6
#define BMP_CMD_TEMP         0x2E
#define BMP_CMD_PRES_OSS0    0x34

#define I2C0_PORT I2C_NUM_0
#define I2C_TIMEOUT pdMS_TO_TICKS(50)

/* ---------------- State ---------------- */
/* uint16_t, not uint8_t: SENSOR_OK_IMU2 lives at bit 8 because the
   downlinked present byte has no free bit left. Only the low 8 bits
   are ever serialised. */
static uint16_t s_present = 0;
static bool s_mag_is_qmc = false;
static bool s_mag_is_p = false;      /* QMC5883P at 0x2C (reported as QMC, counts rescaled) */

/* Hard-iron calibration of the external magnetometer. A magnetised part near the sensor adds a
   constant offset that can be as large as the Earth's horizontal field; uncorrected, the heading only
   sweeps part of the circle. While the craft is rotated the per-axis min/max are tracked; once every
   axis has seen a span of MAG_CAL_SPAN_UT the centre is subtracted from every reading (and from the
   downlinked field). TC SENSOR_RESET with the MAG bit restarts it. */
#define MAG_CAL_SPAN_UT 20
static int32_t s_mag_min[3], s_mag_max[3];
static bool s_mag_cal_valid = false;
static void mag_cal_reset(void)
{
    for (int i = 0; i < 3; i++) { s_mag_min[i] = INT32_MAX; s_mag_max[i] = INT32_MIN; }
    s_mag_cal_valid = false;
}
static bool s_bno_mag_dead = false;   /* BNO055 mag die delivers no data */
static const char *s_bno_mode_name = "none";
static bool s_bno_absolute_heading = false;
static bool s_bno_mag_in_fusion = false;
static uint8_t s_bno_chosen = 0;
/* Last real magnetometer reading, taken in AMG (non-fusion) mode. No fusion
   mode on this chip exposes raw MAG_DATA — surveyed all five, 0/10 samples
   each — so this is the only way to see the field at all. Held here and
   re-taken on command rather than continuously, because sampling it means
   dropping fusion for ~600 ms and losing its calibration. */
static int16_t s_bno_mag_last[3] = {0,0,0};
static uint32_t s_bno_mag_age_s = 0;
static volatile bool s_bno_mag_resample = false;
static void bno055_sample_mag_now(void);

typedef struct {
    bool ok;
    uint8_t fail;
    bool mag_dead, abs_heading, mag_in_fusion;
    const char *mode_name;
    uint8_t chosen;
    int16_t mag_last[3];
    uint32_t mag_age_s;
} bno_dev_t;
static bno_dev_t s_bno[BNO_MAX] = { { .mode_name = "none" }, { .mode_name = "none" } };
static int s_bno_cur = 0;

/* Park the current device's state and make device i current. Only the I2C0 sensor task calls this. */
static void bno_select(int i)
{
    bno_dev_t *c = &s_bno[s_bno_cur];
    c->mag_dead = s_bno_mag_dead; c->abs_heading = s_bno_absolute_heading;
    c->mag_in_fusion = s_bno_mag_in_fusion; c->mode_name = s_bno_mode_name; c->chosen = s_bno_chosen;
    memcpy(c->mag_last, s_bno_mag_last, sizeof c->mag_last); c->mag_age_s = s_bno_mag_age_s;
    s_bno_cur = i; c = &s_bno[i];
    s_bno_mag_dead = c->mag_dead; s_bno_absolute_heading = c->abs_heading;
    s_bno_mag_in_fusion = c->mag_in_fusion; s_bno_mode_name = c->mode_name; s_bno_chosen = c->chosen;
    memcpy(s_bno_mag_last, c->mag_last, sizeof c->mag_last); s_bno_mag_age_s = c->mag_age_s;
    s_bno_addr = s_bno_addrs[i];
}

static int bno_count(void)
{
    int n = 0;
    for (int i = 0; i < BNO_MAX; i++) n += s_bno[i].ok;
    return n;
}

static int bno_first_ok(void)
{
    for (int i = 0; i < BNO_MAX; i++) if (s_bno[i].ok) return i;
    return 0;
}

/* BMP180 calibration coefficients (datasheet names) */
static struct {
    int16_t  ac1, ac2, ac3, b1, b2, mb, mc, md;
    uint16_t ac4, ac5, ac6;
} s_bmp;

/* ---------------- Low-level helpers ---------------- */
static esp_err_t reg_write(i2c_port_t port, uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_write_to_device(port, addr, buf, 2, I2C_TIMEOUT);
}

static esp_err_t reg_read(i2c_port_t port, uint8_t addr, uint8_t reg,
                          uint8_t *dst, size_t len)
{
    return i2c_master_write_read_device(port, addr, &reg, 1, dst, len, I2C_TIMEOUT);
}

static bool dev_probe(i2c_port_t port, uint8_t addr)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(port, cmd, I2C_TIMEOUT);
    i2c_cmd_link_delete(cmd);
    return err == ESP_OK;
}

/* The ADS1115 config register is 16-bit; every other device on this bus has
   8-bit registers, so reg_write() (which writes exactly one data byte) does
   not fit. */
static esp_err_t reg_write16(i2c_port_t port, uint8_t addr, uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_master_write_to_device(port, addr, buf, 3, I2C_TIMEOUT);
}

/* ---------------- ADS1115 coarse sun sensor ----------------
   Four photodiodes, each loaded by 9.1 kOhm to ground, read single-ended.
   The photocurrent develops a voltage across the load, so each channel is a
   monotonic measure of the light on that diode. */
#define ADS_REG_CONV    0x00
#define ADS_REG_CONFIG  0x01

/* OS=1 (start conversion), PGA=+/-4.096 V, MODE=1 single-shot, DR=128 SPS,
   comparator disabled. +/-4.096 V rather than +/-2.048 V is deliberate: the
   diodes sit on a 3.3 V rail, and a clipped channel would silently flat-top
   exactly the reading the sun vector depends on. */
/* 0x8383, not 0x8283. Bit 8 is MODE: 1 = single-shot, 0 = continuous. It was
   0, so the part sat in continuous-conversion mode where the OS bit never
   reports "conversion complete" for a triggered read — every channel then
   timed out with "conversion never completed" and the driver dropped the
   sensor as failed. Bit layout, MSB first:
     bit15 OS=1 (start)  bits14-12 MUX (OR'd in per channel)
     bits11-9 PGA=001 (+/-4.096 V)  bit8 MODE=1 (single-shot)
     bits7-5 DR=100 (128 SPS)  bits4-0 comparator disabled */
#define ADS_CFG_BASE    0x8383u
#define ADS_CFG_MUX(ch) ((uint16_t)(ADS_CFG_BASE | (((0x4u | (ch)) & 0x7u) << 12)))
#define ADS_FS_MV       4096
#define ADS_FULL_SCALE  32767

static uint8_t s_ads_addr = 0;   /* 0 = not found */

static bool ads1115_init(void)
{
    for (uint8_t a = ADS1115_ADDR_LO; a <= ADS1115_ADDR_HI; a++) {
        if (!dev_probe(I2C0_PORT, a)) continue;
        /* An address ACK alone is not proof. Read the config register back
           and reject an open bus floating to all-ones or all-zeros. */
        uint8_t cfg[2] = {0};
        bool read_ok = false;
        for (int retry = 0; retry < 3; retry++) {
            if (reg_read(I2C0_PORT, a, ADS_REG_CONFIG, cfg, 2) == ESP_OK) {
                read_ok = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (!read_ok) continue;
        uint16_t v = ((uint16_t)cfg[0] << 8) | cfg[1];
        if (v == 0xFFFF || v == 0x0000) continue;
        s_ads_addr = a;
        ESP_LOGI(TAG, "ADS1115 online at 0x%02X (sun sensor, 4 ch, cfg=0x%04X)", a, v);
        return true;
    }
    ESP_LOGW(TAG, "ADS1115: no response at 0x48-0x4B - sun sensor not wired or unpowered");
    return false;
}

/* One single-shot conversion. Polls the OS bit rather than delaying blindly:
   CONFIG_FREERTOS_HZ is 100, so a tick is 10 ms and pdMS_TO_TICKS(5)
   truncates to zero - the same trap that already bit the BMP180. */
static bool ads1115_read_channel(uint8_t ch, uint16_t *mv_out)
{
    if (reg_write16(I2C0_PORT, s_ads_addr, ADS_REG_CONFIG, ADS_CFG_MUX(ch)) != ESP_OK)
        return false;

    bool ready = false;
    for (int i = 0; i < 12; i++) {          /* bounded: ~120 ms worst case */
        uint8_t cfg[2];
        if (reg_read(I2C0_PORT, s_ads_addr, ADS_REG_CONFIG, cfg, 2) != ESP_OK)
            return false;
        if (cfg[0] & 0x80) { ready = true; break; }   /* OS set = conversion done */
        vTaskDelay(1);
    }
    if (!ready) {
        ESP_LOGW(TAG, "ADS1115: channel %u conversion never completed", ch);
        return false;
    }

    uint8_t raw[2];
    if (reg_read(I2C0_PORT, s_ads_addr, ADS_REG_CONV, raw, 2) != ESP_OK) return false;
    int16_t counts = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    if (counts < 0) counts = 0;             /* single-ended: no negative light */
    *mv_out = (uint16_t)(((int32_t)counts * ADS_FS_MV) / ADS_FULL_SCALE);
    return true;
}

static bool ads1115_read(imu_baro_reading_t *r)
{
    r->sun_saturated = 0;
    for (uint8_t ch = 0; ch < ADS1115_CH_COUNT; ch++) {
        uint16_t mv = 0;
        if (!ads1115_read_channel(ch, &mv)) return false;
        r->sun_mv[ch] = mv;
        if (mv >= (ADS_FS_MV - 8)) r->sun_saturated |= (uint8_t)(1u << ch);
    }
    r->sun_addr = s_ads_addr;
    return true;
}

static bool bus_init(i2c_port_t port, int sda, int scl, uint32_t hz)
{
    i2c_config_t cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = hz,
    };
    if (i2c_param_config(port, &cfg) != ESP_OK) return false;
    if (i2c_driver_install(port, I2C_MODE_MASTER, 0, 0, 0) != ESP_OK) return false;

    /* Widen the SCL-low (clock-stretch) timeout to the hardware maximum.
       i2c_param_config leaves it at 10 bus cycles — 25 us at 400 kHz, 100 us
       at 100 kHz — but the BNO055 holds SCL low for far longer than that
       while it services a register access. With the default, the chip ACKs
       its address and then every data read comes back ESP_ERR_TIMEOUT: the
       exact "0x28 is on the bus but CHIP_ID is unreadable" symptom this
       board was showing. The MPU never clock-stretches, which is why it was
       the only device that worked. 0xFFFFF APB cycles is ~13 ms on ESP32. */
    static const int tout_candidates[] = { 0xFFFFF, 0x1FFFF, 0xFFFF, 0x1FFF };
    for (size_t i = 0; i < sizeof(tout_candidates) / sizeof(tout_candidates[0]); i++) {
        if (i2c_set_timeout(port, tout_candidates[i]) == ESP_OK) {
            ESP_LOGI(TAG, "I2C%d SCL-stretch timeout = %d APB cycles (~%d us)",
                     (int)port, tout_candidates[i], tout_candidates[i] / 80);
            break;
        }
    }
    return true;
}

/* ---------------- BNO055 ---------------- */
static bool bno055_init(void)
{
    uint8_t id = 0;

    /* Two-stage init. An earlier boot log showed this board ACKing 0x28 while
       every chip-ID read failed — originally read as a supply brownout on the
       reset-current spike, but the real cause was the ESP32's SCL-stretch
       timeout being ~40x too short for the BNO055 (now widened in bus_init).
       The GENTLE path is still tried first — read the chip-ID as-is and
       configure without resetting — falling back to a hard reset only if the
       chip-ID is not already readable. */
    bool got_id = false;
    esp_err_t last_err = ESP_FAIL;

    /* Force register page 0 first. After an ESP32-only reboot the BNO055
       keeps whatever page it was left on, and on page 1 address 0x00 is not
       CHIP_ID — the read succeeds but returns the wrong byte, so the chip
       looks dead while it is perfectly healthy. */
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_PAGE_ID, 0x00);
    vTaskDelay(1);   /* not pdMS_TO_TICKS(5): that is 0 ticks at 100 Hz */

    for (int attempt = 0; attempt < 5; attempt++) {
        last_err = reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_CHIP_ID, &id, 1);
        if (last_err == ESP_OK && id == 0xA0) {
            got_id = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (!got_id) {
        /* Gentle read failed — attempt one software reset as a last resort. */
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
        vTaskDelay(pdMS_TO_TICKS(25));
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_SYS_TRIG, 0x20);   /* RST_SYS */
        vTaskDelay(pdMS_TO_TICKS(700));                                 /* POR time */
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_PAGE_ID, 0x00);
        for (int attempt = 0; attempt < 10; attempt++) {
            last_err = reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_CHIP_ID, &id, 1);
            if (last_err == ESP_OK && id == 0xA0) {
                got_id = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

    if (!got_id) {
        if (dev_probe(I2C0_PORT, BNO055_ADDR))
            ESP_LOGW(TAG, "BNO055: 0x28 ACKs but CHIP_ID unreadable even after reset "
                          "(last read %s, byte=0x%02X). %s", esp_err_to_name(last_err), id,
                     last_err == ESP_ERR_TIMEOUT
                         ? "ESP_ERR_TIMEOUT means the chip is holding SCL low longer than the "
                           "master allows — the SCL-stretch timeout should already be at max, so "
                           "check for a sagging 3V3 rail (add 10uF across its VCC-GND)."
                         : "Give it a solid, dedicated 3V3 rail, and if the board has an nRST "
                           "pin, tie it HIGH to 3V3 so it can't float-reset.");
        else if (dev_probe(I2C0_PORT, 0x29))
            ESP_LOGW(TAG, "BNO055: nothing at 0x28 but 0x29 ACKs — set ADR pin low, or change BNO055_ADDR to 0x29");
        else
            ESP_LOGW(TAG, "BNO055: no response at 0x28/0x29 — not powered or not wired");
        return false;
    }

    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(25));
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_PWR_MODE, 0x00);      /* normal power */
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_SYS_TRIG, 0x00);      /* internal osc */
    vTaskDelay(pdMS_TO_TICKS(10));
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_NDOF);
    vTaskDelay(pdMS_TO_TICKS(20));                                     /* mode switch time */

    /* Read back what the chip actually thinks it is doing. Without this,
       "mag reads exactly 0 while accel and gyro are fine" is unattributable:
       it could be a mode that never took, a failed self-test on the mag die
       (counterfeit or damaged BMM150), or a fusion error. */
    uint8_t opr = 0, st = 0, sys = 0, err = 0;
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE,   &opr, 1);
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_ST_RESULT,  &st,  1);
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_SYS_STATUS, &sys, 1);
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_SYS_ERR,    &err, 1);
    ESP_LOGI(TAG, "BNO055 online: CHIP_ID=0x%02X OPR_MODE=0x%02X (want 0x0C) "
                  "ST_RESULT=0x%02X SYS_STATUS=%u SYS_ERR=%u",
             id, opr & 0x0F, st, sys, err);
    ESP_LOGI(TAG, "BNO055 self-test: ACC=%s MAG=%s GYR=%s MCU=%s",
             (st & 0x01) ? "pass" : "FAIL", (st & 0x02) ? "pass" : "FAIL",
             (st & 0x04) ? "pass" : "FAIL", (st & 0x08) ? "pass" : "FAIL");
    if (!(st & 0x02))
        ESP_LOGW(TAG, "BNO055: magnetometer self-test FAILED — the BMM150 mag die is not "
                      "responding. Its raw mag registers will stay 0 and NDOF has no heading "
                      "reference (expect quat_z pinned at 0). Common on counterfeit BNO055 "
                      "modules; roll/pitch from accel+gyro remain valid.");
    /* ---- Magnetometer: configuration first, verdict second ----------------
       Before writing the mag off as dead hardware, rule out the two things
       that make a perfectly good BMM150 output zeros:

         a) MAG_CONFIG (page 1, reg 0x09) left in SLEEP or SUSPEND power mode.
            Nothing we had read so far lives on page 1, so this had never been
            checked. A suspended mag reports a valid MAG_ID and passes its
            self-test while producing no data at all — exactly our symptom.
         b) Not enough settling time in AMG before the first sample. The mag
            runs at 10-30 Hz, far slower than the accel, so one immediate read
            after a mode change can legitimately land on an all-zero register.

       Only if the mag still produces nothing after being explicitly configured
       for normal power / high accuracy / 20 Hz AND sampled over a full second
       is "the die is dead" a fair conclusion.

       Note calibration is NOT a candidate explanation, whatever the forum
       advice says: CALIB_STAT gates the *fusion* output, not the raw MAG_DATA
       registers. An uncalibrated magnetometer still streams raw counts. Zero
       raw counts is a data-path fault, not a calibration state. */
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(30));

    /* Axis remap and unit selection, read and normalised while still in CONFIG.
       An invalid remap (two logical axes pointing at the same physical one) is
       a documented cause of SYS_ERR 9 "fusion configuration error", and a chip
       left in a bad remap by earlier code keeps it across a soft reset. These
       are cheap to force back to the datasheet defaults. */
    uint8_t amap = 0xFF, asign = 0xFF, usel = 0xFF;
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_AXIS_MAP,  &amap,  1);
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_AXIS_SIGN, &asign, 1);
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_UNIT_SEL,  &usel,  1);
    ESP_LOGI(TAG, "BNO055 AXIS_MAP=0x%02X (default 0x24) AXIS_SIGN=0x%02X (default 0x00) UNIT_SEL=0x%02X",
             amap, asign, usel);
    if (amap != 0x24 || asign != 0x00) {
        ESP_LOGW(TAG, "BNO055 axis remap is non-default — restoring 0x24/0x00");
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_AXIS_MAP,  0x24);
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_AXIS_SIGN, 0x00);
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    uint8_t magcfg_before = 0xFF, magcfg_after = 0xFF;
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_PAGE_ID, 1);
    vTaskDelay(1);
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_P1_MAG_CONFIG, &magcfg_before, 1);

    static const char *PWR[] = {"normal","sleep","SUSPEND","force"};
    static const char *OPM[] = {"low power","regular","enhanced","high accuracy"};
    static const uint8_t ODR[] = {2,6,8,10,15,20,25,30};
    ESP_LOGI(TAG, "BNO055 MAG_CONFIG=0x%02X -> power=%s mode=%s rate=%uHz",
             magcfg_before, PWR[(magcfg_before >> 5) & 3],
             OPM[(magcfg_before >> 3) & 3], ODR[magcfg_before & 7]);
    if (((magcfg_before >> 5) & 3) != 0)
        ESP_LOGW(TAG, "BNO055 magnetometer was NOT in normal power mode — forcing it on");

    /* normal power (00) | high accuracy (11) | 20 Hz (101) = 0x1D */
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_P1_MAG_CONFIG, 0x1D);
    vTaskDelay(pdMS_TO_TICKS(20));
    reg_read(I2C0_PORT, BNO055_ADDR, BNO055_P1_MAG_CONFIG, &magcfg_after, 1);
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_PAGE_ID, 0);
    vTaskDelay(1);

    if (magcfg_after != 0x1D)
        ESP_LOGW(TAG, "BNO055 MAG_CONFIG write did not stick (wrote 0x1D, read back 0x%02X)",
                 magcfg_after);

    /* Sample raw mag in AMG over a full second — 20 samples at 50 ms. */
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_AMG);
    vTaskDelay(pdMS_TO_TICKS(100));
    uint8_t mg[6] = {0};
    int nonzero = 0;
    int16_t last[3] = {0,0,0};
    for (int i = 0; i < 20; i++) {
        if (reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_MAG_X_L, mg, 6) == ESP_OK) {
            last[0] = (int16_t)((mg[1]<<8)|mg[0]);
            last[1] = (int16_t)((mg[3]<<8)|mg[2]);
            last[2] = (int16_t)((mg[5]<<8)|mg[4]);
            if (last[0] || last[1] || last[2]) nonzero++;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_bno_mag_dead = (nonzero == 0);
    if (nonzero) {
        s_bno_mag_last[0] = last[0];
        s_bno_mag_last[1] = last[1];
        s_bno_mag_last[2] = last[2];
        s_bno_mag_age_s = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
    }
    ESP_LOGI(TAG, "BNO055 AMG mag sampling: %d/20 samples non-zero, last=[%d %d %d]",
             nonzero, last[0], last[1], last[2]);

    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(30));
    /* Fusion-mode ladder.

       NDOF is not the only way to get a heading, and on this chip it is the one
       that will not start: SYS_ERR stays 9 with a default axis map, default
       units, a healthy mag and healthy accel/gyro. Rather than give up on
       absolute heading because one mode is broken, walk the modes in order of
       what they buy us and keep the first that actually runs.

         NDOF      9-DoF, absolute heading, auto mag calibration
         NDOF_FMC  same without fast magnetic calibration
         COMPASS   accel+mag, absolute heading, no gyro  <- still absolute
         M4G       accel+gyro+mag, relative heading
         IMU       accel+gyro, relative heading          <- last resort

       A mode counts as working only if SYS_ERR clears AND the quaternion is a
       real unit quaternion. Reporting "NDOF enabled" while the fusion sits in
       an error state is how the earlier version of this talked itself into
       calling a working magnetometer dead. */
    static const struct { uint8_t mode; const char *name; bool absolute; } LADDER[] = {
        { BNO055_MODE_NDOF,     "NDOF",     true  },
        { BNO055_MODE_NDOF_FMC, "NDOF_FMC", true  },
        { BNO055_MODE_COMPASS,  "COMPASS",  true  },
        { BNO055_MODE_M4G,      "M4G",      false },
        { BNO055_MODE_IMU,      "IMUPLUS",  false },
    };
    s_bno_mode_name = "none";
    s_bno_absolute_heading = false;

    for (size_t i = s_bno_mag_dead ? 4 : 0; i < sizeof(LADDER)/sizeof(LADDER[0]); i++) {
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
        vTaskDelay(pdMS_TO_TICKS(30));
        reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, LADDER[i].mode);
        vTaskDelay(pdMS_TO_TICKS(250));

        uint8_t se = 0, qb[8] = {0};
        reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_SYS_ERR, &se, 1);
        reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_QUAT_W_L, qb, 8);
        int32_t qw = (int16_t)((qb[1]<<8)|qb[0]), qx = (int16_t)((qb[3]<<8)|qb[2]);
        int32_t qy = (int16_t)((qb[5]<<8)|qb[4]), qz = (int16_t)((qb[7]<<8)|qb[6]);
        int32_t n2 = qw*qw + qx*qx + qy*qy + qz*qz;
        /* |q| should be 16384; accept 12000..20000 to allow for settling */
        bool q_ok = (n2 > 12000*12000) && (n2 < 20000*20000);

        /* Gate on the quaternion, NOT on SYS_ERR.

           SYS_ERR reads 9 on this chip in every single fusion mode, including
           IMUPLUS, which visibly produces a correct attitude. It is a latched
           value that never clears — so treating it as a live health bit
           rejected every working mode and left the driver claiming no fusion
           at all. A unit-norm quaternion is the honest test of whether fusion
           is running; SYS_ERR is logged for the record and nothing more. */
        /* Does this mode expose raw MAG_DATA? Sample repeatedly rather than
           once — the same too-fast-read that made the mag look dead in the
           first place would make every mode look like it hides the registers. */
        int magn = 0;
        int16_t mlast[3] = {0,0,0};
        for (int k = 0; k < 10; k++) {
            uint8_t mb[6] = {0};
            if (reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_MAG_X_L, mb, 6) == ESP_OK) {
                mlast[0] = (int16_t)((mb[1]<<8)|mb[0]);
                mlast[1] = (int16_t)((mb[3]<<8)|mb[2]);
                mlast[2] = (int16_t)((mb[5]<<8)|mb[4]);
                if (mlast[0] || mlast[1] || mlast[2]) magn++;
            }
            vTaskDelay(pdMS_TO_TICKS(30));
        }

        ESP_LOGI(TAG, "BNO055 try %-8s SYS_ERR=%u q=[%ld %ld %ld %ld] |q|=%ld  magraw=%d/10 [%d %d %d]  %s",
                 LADDER[i].name, se, (long)qw, (long)qx, (long)qy, (long)qz,
                 (long)(n2 > 0 ? (int32_t)sqrt((double)n2) : 0),
                 magn, mlast[0], mlast[1], mlast[2],
                 q_ok ? "OK" : "rejected");

        if (q_ok && s_bno_mode_name[0] == 'n') {   /* keep the first that works */
            s_bno_mode_name = LADDER[i].name;
            s_bno_absolute_heading = LADDER[i].absolute;
            s_bno_mag_in_fusion = (magn > 0);
            s_bno_chosen = LADDER[i].mode;
        }
    }

    /* Re-enter whichever mode won, since the survey left us in the last one. */
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(30));
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE,
              s_bno_chosen ? s_bno_chosen : BNO055_MODE_IMU);
    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_LOGI(TAG, "BNO055 raw MAG_DATA during fusion: %s",
             s_bno_mag_in_fusion ? "exposed" : "NOT exposed (fusion uses it internally)");
    ESP_LOGI(TAG, "BNO055 fusion mode: %s — heading is %s", s_bno_mode_name,
             s_bno_absolute_heading ? "ABSOLUTE (magnetometer referenced)"
                                    : "RELATIVE (drifts, no magnetic reference)");

    if (s_bno_mag_dead) {
        pus_event(PUS_SEV_HIGH, PUS_EVT_BNO_MAG_DEAD, magcfg_before, magcfg_after);
        ESP_LOGW(TAG, "BNO055 magnetometer produced 0/20 raw samples in AMG even after being "
                      "set to normal power / high accuracy / 20Hz (MAG_CONFIG 0x%02X->0x%02X). "
                      "Calibration is not the explanation: CALIB_STAT gates the fusion output, "
                      "not the raw MAG_DATA registers.", magcfg_before, magcfg_after);
    } else if (!s_bno_absolute_heading) {
        pus_event(PUS_SEV_MEDIUM, PUS_EVT_BNO_MAG_DEAD, magcfg_before, 0xFFFF);
        ESP_LOGW(TAG, "BNO055 magnetometer WORKS (20/20 raw samples in AMG) but every "
                      "magnetometer-referenced fusion mode refused to start. Running %s: "
                      "roll and pitch are valid, yaw is relative. The mag die is fine — "
                      "this chip's 9-DoF fusion firmware is not.", s_bno_mode_name);
    }

    if (err)
        ESP_LOGW(TAG, "BNO055 SYS_ERR=%u (1=periph init, 2=system init, 3=self-test fail, "
                      "4=reg value out of range, 5=reg addr out of range, 6=reg write fail, "
                      "7=low-power mode unavailable, 8=accel power mode unavailable, "
                      "9=fusion config error, 10=sensor config error)", err);
    return true;
}

static bool bno055_read(imu_baro_reading_t *r)
{
    /* Three separate 6-byte bursts, NOT one 18-byte burst spanning
       0x08..0x19. With the single long burst the accel (offsets 0-5) and
       gyro (12-17) came back correct while the magnetometer in the middle
       (6-11) read exactly 0 every cycle — even though the chip's own
       ST_RESULT reported the mag self-test passing and CALIB_STAT reached
       mag=3, which is only reachable if the mag is actually feeding the
       fusion. The mag data was fine inside the chip; the long burst was
       not returning it. Every Bosch/Adafruit reference driver reads these
       three blocks independently, so do the same. */
    uint8_t a[6], m[6], g[6];
    esp_err_t e = reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_ACC_X_L, a, 6);
    if (e == ESP_OK) e = reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_MAG_X_L, m, 6);
    if (e == ESP_OK) e = reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_GYR_X_L, g, 6);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "BNO055 read failed (%s) — dropping from present set; "
                 "check 3V3 supply stability and I2C wiring to 0x28",
                 esp_err_to_name(e));
        return false;
    }
    #define LE16(buf, i) ((int16_t)((buf[(i)+1] << 8) | buf[(i)]))
    r->bno_accel_x = LE16(a, 0); r->bno_accel_y = LE16(a, 2); r->bno_accel_z = LE16(a, 4);
    r->bno_mag_x   = LE16(m, 0); r->bno_mag_y   = LE16(m, 2); r->bno_mag_z   = LE16(m, 4);
    r->bno_gyro_x  = LE16(g, 0); r->bno_gyro_y  = LE16(g, 2); r->bno_gyro_z  = LE16(g, 4);
    #undef LE16

    uint8_t q[8];
    if (reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_QUAT_W_L, q, 8) != ESP_OK)
        return false;
    /* Registers are little-endian; raw unit is 1 LSB = 1/2^14 -> matches payload */
    r->quat_w = (int16_t)((q[1] << 8) | q[0]);
    r->quat_x = (int16_t)((q[3] << 8) | q[2]);
    r->quat_y = (int16_t)((q[5] << 8) | q[4]);
    r->quat_z = (int16_t)((q[7] << 8) | q[6]);

    uint8_t t;
    if (reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_TEMP, &t, 1) == ESP_OK)
        r->bno_temp_c = (int8_t)t;

    /* NDOF fusion quality depends on runtime calibration (0=uncalibrated,
       3=fully calibrated per subsystem). Log every ~15 s only when it moves,
       so the ground can tell "bad heading" from "not calibrated yet". */
    static uint8_t last_calib = 0xFF;
    static uint32_t last_calib_log = 0;
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if (now_ms - last_calib_log > 15000) {
        last_calib_log = now_ms;
        uint8_t c;
        if (reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_CALIB_ST, &c, 1) == ESP_OK && c != last_calib) {
            last_calib = c;
            ESP_LOGI(TAG, "BNO055 calib: sys=%u gyr=%u acc=%u mag=%u (0=none 3=full)",
                     (c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3, c & 3);
        }
    }
    return true;
}

/* ---------------- Inertial measurement units ----------------

   There can be TWO of these on the bus and they are NOT the same part:

     - the IMU buried inside a GY-87 / HW-123 10-DoF board, which is an
       MPU6050 and reports WHO_AM_I 0x68. It is also the gateway to that
       board's HMC5883L and BMP180, which hang off its auxiliary I2C pins.
     - a standalone MPU6500 breakout, which reports WHO_AM_I 0x70 (or 0x60
       on the widely sold clone).

   Both default to I2C address 0x68, so putting both on one bus without
   strapping AD0 high on one of them is an address collision: they answer
   together and their read data collides on SDA. This driver therefore
   probes 0x68 AND 0x69 and keeps each in its own slot with its own
   identity, instead of the previous single-address probe that filed every
   variant under one presence bit and reported them as the same chip. */

#define IMU_SLOTS 2
static uint8_t s_imu_addr[IMU_SLOTS];   /* 0 = slot empty          */
static uint8_t s_imu_who[IMU_SLOTS];    /* raw WHO_AM_I as read    */

/* Name a part from its WHO_AM_I. Distinguishing 0x68 from 0x70 is the whole
   point: 0x68 is an MPU6050 (so, in this build, the HW-123 board) and 0x70
   is a genuine standalone MPU6500. */
static const char *imu_variant_name(uint8_t who)
{
    switch (who) {
    case 0x68: return "MPU6050 (GY-87/HW-123 10-DoF board)";
    case 0x70: return "MPU6500 (standalone, 6-axis, no magnetometer)";
    case 0x60: return "MPU6500 clone";
    case 0x71: return "MPU9250";
    case 0x73: return "MPU9255";
    default:   return "unknown";
    }
}

static bool imu_is_known(uint8_t who)
{
    return who != 0x00 && who != 0xFF;
}

/* Probe one address and, if a supported part answers, wake it and open its
   auxiliary bus. Harmless on a standalone part whose aux pins go nowhere. */
static bool imu_probe_at(uint8_t addr, int slot)
{
    uint8_t who = 0;
    if (reg_read(I2C0_PORT, addr, MPU_REG_WHO_AM_I, &who, 1) != ESP_OK)
        return false;
    if (!imu_is_known(who)) {
        ESP_LOGW(TAG, "IMU at 0x%02X: WHO_AM_I 0x%02X is not a valid IMU ID — treating as absent", addr, who);
        return false;
    }

    reg_write(I2C0_PORT, addr, MPU_REG_PWR_MGMT_1, 0x01);  /* clk = PLL, wake */
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Open the auxiliary I2C bus onto the main bus.

       GY-87 / HW-123 style boards wire the HMC5883L and the BMP180 to the
       MPU's AUXILIARY I2C pins (XDA/XCL), NOT to the main bus. Until the MPU
       is put in bypass mode those two chips are invisible to the ESP32 — a
       scan sees 0x68 and nothing else, which is exactly what this board was
       reporting (present bitmap stuck at 0x04 for every downlinked frame).

       Clearing I2C_MST_EN releases the MPU's own aux-bus master and setting
       BYPASS_EN ties XDA/XCL through to SDA/SCL. On a genuine MPU9250 it is
       also how the on-die AK8963 magnetometer (0x0C) becomes reachable. */
    reg_write(I2C0_PORT, addr, MPU_REG_USER_CTRL,   0x00);
    reg_write(I2C0_PORT, addr, MPU_REG_INT_PIN_CFG, 0x02);
    vTaskDelay(pdMS_TO_TICKS(10));

    s_imu_addr[slot] = addr;
    s_imu_who[slot]  = who;
    ESP_LOGI(TAG, "IMU slot %d online at 0x%02X: %s (WHO_AM_I=0x%02X), "
                  "aux-I2C bypass enabled",
             slot, addr, imu_variant_name(who), who);
    return true;
}

/* Scan both possible addresses. Returns a SENSOR_OK_* bitmap of what answered:
   slot 0 -> SENSOR_OK_MPU9250, slot 1 -> SENSOR_OK_IMU2. */
static uint16_t imu_init(void)
{
    static const uint8_t addrs[IMU_SLOTS] = { MPU_ADDR_AD0_LOW, MPU_ADDR_AD0_HIGH };
    static bool warned_collision = false;
    uint16_t got = 0;
    int found = 0;

    for (int i = 0; i < IMU_SLOTS; i++) {
        const uint8_t addr = addrs[i];

        /* Already claimed by a slot from an earlier pass? Nothing to re-probe.
           Checking every slot (not just the one we are about to fill) is what
           keeps a re-probe from writing 0x69 over a slot already holding
           0x68. */
        int held = -1;
        for (int k = 0; k < IMU_SLOTS; k++)
            if (s_imu_addr[k] == addr) held = k;
        if (held >= 0) {
            got |= (held == 0) ? SENSOR_OK_MPU9250 : SENSOR_OK_IMU2;
            found++;
            continue;
        }

        int slot = -1;
        for (int k = 0; k < IMU_SLOTS; k++)
            if (!s_imu_addr[k]) { slot = k; break; }
        if (slot < 0) break;

        if (imu_probe_at(addr, slot)) {
            got |= (slot == 0) ? SENSOR_OK_MPU9250 : SENSOR_OK_IMU2;
            found++;
        }
    }

    /* Warn once, not on every 10 s re-probe. */
    if (found == 1 && !warned_collision) {
        warned_collision = true;
        ESP_LOGW(TAG, "Only ONE IMU answered (0x%02X = %s). If a GY-87/HW-123 AND a "
                      "standalone MPU6500 are both wired in, they are colliding: both "
                      "default to 0x68. Tie AD0 HIGH on one board to move it to 0x69 — "
                      "two parts cannot share one I2C address.",
                 s_imu_addr[0], imu_variant_name(s_imu_who[0]));
    } else if (found == 2) {
        warned_collision = false;
    }
    return got;
}

/* Read one slot's accel+gyro block into the supplied triples. */
static bool imu_read_slot(int slot, int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t b[14];
    if (!s_imu_addr[slot]) return false;
    if (reg_read(I2C0_PORT, s_imu_addr[slot], MPU_REG_ACCEL_XOUT_H, b, 14) != ESP_OK)
        return false;
    *ax = (int16_t)((b[0]  << 8) | b[1]);
    *ay = (int16_t)((b[2]  << 8) | b[3]);
    *az = (int16_t)((b[4]  << 8) | b[5]);
    *gx = (int16_t)((b[8]  << 8) | b[9]);
    *gy = (int16_t)((b[10] << 8) | b[11]);
    *gz = (int16_t)((b[12] << 8) | b[13]);
    return true;
}

static bool mpu9250_read(imu_baro_reading_t *r)
{
    return imu_read_slot(0, &r->accel_x, &r->accel_y, &r->accel_z,
                            &r->gyro_x,  &r->gyro_y,  &r->gyro_z);
}

static bool imu2_read(imu_baro_reading_t *r)
{
    return imu_read_slot(1, &r->accel2_x, &r->accel2_y, &r->accel2_z,
                            &r->gyro2_x,  &r->gyro2_y,  &r->gyro2_z);
}

/* ---------------- HMC5883L / QMC5883L ---------------- */
static bool mag_init(void)
{
    mag_cal_reset();
    uint8_t id[3] = {0};
    if (reg_read(I2C0_PORT, HMC5883L_ADDR, HMC_REG_ID_A, id, 3) == ESP_OK &&
        id[0] == 'H' && id[1] == '4' && id[2] == '3') {
        reg_write(I2C0_PORT, HMC5883L_ADDR, HMC_REG_CFG_A, 0x70); /* 8 avg, 15 Hz */
        reg_write(I2C0_PORT, HMC5883L_ADDR, HMC_REG_MODE,  0x00); /* continuous   */
        s_mag_is_qmc = false;
        ESP_LOGI(TAG, "HMC5883L magnetometer online");
        return true;
    }
    /* Many GY-273 "HMC5883L" boards are actually QMC5883L @ 0x0D */
    if (dev_probe(I2C0_PORT, QMC5883L_ADDR)) {
        reg_write(I2C0_PORT, QMC5883L_ADDR, QMC_REG_SET_RESET, 0x01);
        /* OSR=512, RNG=8G, ODR=50Hz, continuous */
        reg_write(I2C0_PORT, QMC5883L_ADDR, QMC_REG_CTRL1, 0x0D);
        s_mag_is_qmc = true;
        ESP_LOGI(TAG, "QMC5883L magnetometer online (HMC5883L-compatible board)");
        return true;
    }
    /* QMC5883P @ 0x2C (CHIP_ID 0x80): same init as the team's Task 7 sketch, +-8 G. */
    uint8_t pid = 0;
    if (dev_probe(I2C0_PORT, QMC5883P_ADDR) && reg_read(I2C0_PORT, QMC5883P_ADDR, 0x00, &pid, 1) == ESP_OK && pid == 0x80) {
        reg_write(I2C0_PORT, QMC5883P_ADDR, 0x0B, 0x80);                 /* soft reset */
        vTaskDelay(pdMS_TO_TICKS(20));
        reg_write(I2C0_PORT, QMC5883P_ADDR, 0x29, 0x06);                 /* axis sign */
        reg_write(I2C0_PORT, QMC5883P_ADDR, 0x0B, 0x08);                 /* set/reset on, +-8 G */
        reg_write(I2C0_PORT, QMC5883P_ADDR, 0x0A, 0xCD);                 /* normal mode, 200 Hz */
        s_mag_is_qmc = true;
        s_mag_is_p = true;
        ESP_LOGI(TAG, "QMC5883P magnetometer online at 0x2C");
        return true;
    }
    if (dev_probe(I2C0_PORT, HMC5883L_ADDR))
        ESP_LOGW(TAG, "MAG: 0x1E ACKs but ID bytes not 'H43' — not a genuine HMC5883L");
    else
        ESP_LOGW(TAG, "MAG: no response at 0x1E (HMC), 0x0D (QMC5883L) or 0x2C (QMC5883P) — not powered or not wired");
    return false;
}

static bool mag_read_raw(imu_baro_reading_t *r)
{
    uint8_t b[6];
    if (s_mag_is_p) {
        if (reg_read(I2C0_PORT, QMC5883P_ADDR, 0x01, b, 6) != ESP_OK)
            return false;
        /* 3750 LSB/G at +-8 G -> QMC5883L counts (12000 LSB/G), the unit the downlink carries */
        r->mag_x = (int16_t)(((int16_t)((b[1] << 8) | b[0])) * 16 / 5);
        r->mag_y = (int16_t)(((int16_t)((b[3] << 8) | b[2])) * 16 / 5);
        r->mag_z = (int16_t)(((int16_t)((b[5] << 8) | b[4])) * 16 / 5);
        return true;
    }
    if (s_mag_is_qmc) {
        if (reg_read(I2C0_PORT, QMC5883L_ADDR, QMC_REG_DATA_X_L, b, 6) != ESP_OK)
            return false;
        r->mag_x = (int16_t)((b[1] << 8) | b[0]);   /* QMC: X,Y,Z LSB-first */
        r->mag_y = (int16_t)((b[3] << 8) | b[2]);
        r->mag_z = (int16_t)((b[5] << 8) | b[4]);
    } else {
        if (reg_read(I2C0_PORT, HMC5883L_ADDR, HMC_REG_DATA_X_H, b, 6) != ESP_OK)
            return false;
        r->mag_x = (int16_t)((b[0] << 8) | b[1]);   /* HMC: X,Z,Y MSB-first */
        r->mag_z = (int16_t)((b[2] << 8) | b[3]);
        r->mag_y = (int16_t)((b[4] << 8) | b[5]);
    }
    return true;
}

static bool mag_read(imu_baro_reading_t *r)
{
    if (!mag_read_raw(r)) return false;
    int32_t v[3] = { r->mag_x, r->mag_y, r->mag_z };
    const int32_t per_ut = s_mag_is_qmc ? 120 : 11;          /* counts per uT: QMC 12000 LSB/G, HMC 1090 */
    int32_t min_span = INT32_MAX;
    for (int i = 0; i < 3; i++) {
        if (v[i] < s_mag_min[i]) s_mag_min[i] = v[i];
        if (v[i] > s_mag_max[i]) s_mag_max[i] = v[i];
        int32_t sp = s_mag_max[i] - s_mag_min[i];
        if (sp < min_span) min_span = sp;
    }
    if (!s_mag_cal_valid && min_span >= MAG_CAL_SPAN_UT * per_ut) {
        s_mag_cal_valid = true;
        ESP_LOGI(TAG, "magnetometer hard-iron calibration valid: offsets %ld %ld %ld counts",
                 (long)((s_mag_max[0] + s_mag_min[0]) / 2), (long)((s_mag_max[1] + s_mag_min[1]) / 2),
                 (long)((s_mag_max[2] + s_mag_min[2]) / 2));
        pus_event(PUS_SEV_INFO, PUS_EVT_MAG_CALIBRATED, (uint16_t)(min_span / per_ut), s_mag_is_qmc ? 1 : 0);
    }
    if (s_mag_cal_valid) {
        r->mag_x = (int16_t)(v[0] - (s_mag_max[0] + s_mag_min[0]) / 2);
        r->mag_y = (int16_t)(v[1] - (s_mag_max[1] + s_mag_min[1]) / 2);
        r->mag_z = (int16_t)(v[2] - (s_mag_max[2] + s_mag_min[2]) / 2);
    }
    return true;
}

bool i2c_sensors_mag_calibrated(void) { return s_mag_cal_valid; }

/* ---------------- BMP180 ---------------- */
static bool bmp180_init(void)
{
    uint8_t id = 0;
    if (reg_read(I2C0_PORT, BMP180_ADDR, BMP_REG_CHIP_ID, &id, 1) != ESP_OK || id != 0x55) {
        if (dev_probe(I2C0_PORT, BMP180_ADDR)) {
            if (id == 0x58)
                ESP_LOGW(TAG, "BMP: 0x77 ACKs, CHIP_ID=0x58 — that's a BMP280, not a BMP180 (different driver needed)");
            else
                ESP_LOGW(TAG, "BMP180: 0x77 ACKs but CHIP_ID=0x%02X (expected 0x55)", id);
        } else if (dev_probe(I2C0_PORT, 0x76)) {
            ESP_LOGW(TAG, "BMP: nothing at 0x77 but 0x76 ACKs — likely BMP280 on alt address");
        } else {
            ESP_LOGW(TAG, "BMP180: no response at 0x77 — not powered or not wired");
        }
        return false;
    }
    uint8_t cal[22];
    if (reg_read(I2C0_PORT, BMP180_ADDR, BMP_REG_CAL_START, cal, 22) != ESP_OK)
        return false;
    #define BE16(i) ((int16_t)((cal[i] << 8) | cal[(i)+1]))
    #define BEU16(i) ((uint16_t)((cal[i] << 8) | cal[(i)+1]))
    s_bmp.ac1 = BE16(0);  s_bmp.ac2 = BE16(2);   s_bmp.ac3 = BE16(4);
    s_bmp.ac4 = BEU16(6); s_bmp.ac5 = BEU16(8);  s_bmp.ac6 = BEU16(10);
    s_bmp.b1  = BE16(12); s_bmp.b2  = BE16(14);
    s_bmp.mb  = BE16(16); s_bmp.mc  = BE16(18);  s_bmp.md  = BE16(20);
    #undef BE16
    #undef BEU16
    /* All-0x00 or all-0xFF calibration means a broken read */
    if (s_bmp.ac5 == 0 || s_bmp.ac5 == 0xFFFF) return false;
    ESP_LOGI(TAG, "BMP180 online (calibration loaded)");
    return true;
}

/* Block until the BMP180 finishes the conversion that was just started.

   This used to be a flat vTaskDelay(pdMS_TO_TICKS(5)). With CONFIG_FREERTOS_HZ
   = 100 one tick is 10 ms, so pdMS_TO_TICKS(5) truncates to *zero* ticks and
   vTaskDelay(0) returns without waiting at all. Both conversions need 4.5 ms
   at oss=0, so every read came back with whatever the previous conversion had
   left in the output register — UT and UP were effectively swapped/stale, which
   is why pressure read ~50 kPa (about half of a sane sea-level value) while the
   temperature still looked plausible: the two raw values sit in a similar
   numeric range, so a stale read does not look obviously wrong.

   Polling SCO (CTRL bit 5, set while converting, cleared when the result is
   ready) is self-timing and immune to whatever the tick rate happens to be. */
static bool bmp180_wait_conversion(void)
{
    for (int i = 0; i < 12; i++) {          /* bounded: ~120 ms worst case */
        uint8_t ctrl;
        if (reg_read(I2C0_PORT, BMP180_ADDR, BMP_REG_CTRL, &ctrl, 1) != ESP_OK)
            return false;
        if (!(ctrl & 0x20)) return true;    /* SCO cleared -> conversion done */
        vTaskDelay(1);                      /* one tick, whatever that is */
    }
    ESP_LOGW(TAG, "BMP180: conversion never completed (SCO stuck set)");
    return false;
}

static bool bmp180_read(imu_baro_reading_t *r)
{
    uint8_t b[3];

    /* 1. Uncompensated temperature */
    if (reg_write(I2C0_PORT, BMP180_ADDR, BMP_REG_CTRL, BMP_CMD_TEMP) != ESP_OK)
        return false;
    if (!bmp180_wait_conversion()) return false;
    if (reg_read(I2C0_PORT, BMP180_ADDR, BMP_REG_OUT_MSB, b, 2) != ESP_OK)
        return false;
    int32_t ut = (b[0] << 8) | b[1];

    /* 2. Uncompensated pressure, oversampling 0 */
    if (reg_write(I2C0_PORT, BMP180_ADDR, BMP_REG_CTRL, BMP_CMD_PRES_OSS0) != ESP_OK)
        return false;
    if (!bmp180_wait_conversion()) return false;
    if (reg_read(I2C0_PORT, BMP180_ADDR, BMP_REG_OUT_MSB, b, 3) != ESP_OK)
        return false;
    int32_t up = ((b[0] << 16) | (b[1] << 8) | b[2]) >> 8;

    /* 3. Datasheet compensation algorithm (oss = 0) */
    int32_t x1 = ((ut - (int32_t)s_bmp.ac6) * (int32_t)s_bmp.ac5) >> 15;
    int32_t x2 = ((int32_t)s_bmp.mc << 11) / (x1 + s_bmp.md);
    int32_t b5 = x1 + x2;
    int32_t t  = (b5 + 8) >> 4;                       /* 0.1 degC units */
    r->baro_temp_c_x100 = (int16_t)(t * 10);          /* -> 0.01 degC   */

    int32_t b6 = b5 - 4000;
    x1 = ((int32_t)s_bmp.b2 * ((b6 * b6) >> 12)) >> 11;
    x2 = ((int32_t)s_bmp.ac2 * b6) >> 11;
    int32_t x3 = x1 + x2;
    int32_t b3 = (((((int32_t)s_bmp.ac1 * 4) + x3)) + 2) >> 2;
    x1 = ((int32_t)s_bmp.ac3 * b6) >> 13;
    x2 = ((int32_t)s_bmp.b1 * ((b6 * b6) >> 12)) >> 16;
    x3 = ((x1 + x2) + 2) >> 2;
    uint32_t b4 = ((uint32_t)s_bmp.ac4 * (uint32_t)(x3 + 32768)) >> 15;
    uint32_t b7 = ((uint32_t)up - b3) * 50000;
    int32_t p = (b7 < 0x80000000) ? (int32_t)((b7 << 1) / b4)
                                  : (int32_t)((b7 / b4) << 1);
    x1 = (p >> 8) * (p >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * p) >> 16;
    p += (x1 + x2 + 3791) >> 4;
    r->baro_pressure_pa = p;
    return true;
}

/* ---------------- Public API ---------------- */
static void i2c_bus_scan(void)
{
    /* Print every address that ACKs — ground truth for which sensors are
       physically on the bus, independent of driver chip-ID checks. Expected:
       0x28 BNO055 · 0x68 MPU9250 · 0x0D QMC5883L (or 0x1E HMC5883L) ·
       0x77 BMP180 · 0x48-0x4B ADS1115 sun sensor.
       Missing = wiring/power/pull-up/addr issue. */
    ESP_LOGI(TAG, "I2C0 bus scan (SDA=%d SCL=%d):", I2C0_SDA_GPIO, I2C0_SCL_GPIO);
    int found = 0;
    bool saw_mpu = false;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t e = i2c_master_cmd_begin(I2C0_PORT, cmd, pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);
        if (e == ESP_OK) {
            const char *name =
                addr == 0x28 ? " (BNO055?)"      : addr == 0x29 ? " (BNO055 alt?)" :
                addr == 0x68 ? " (IMU, AD0 low)" : addr == 0x69 ? " (IMU, AD0 high)" :
                addr == 0x0D ? " (QMC5883L?)"    : addr == 0x1E ? " (HMC5883L?)" :
                addr == 0x77 ? " (BMP180/280?)"  : addr == 0x76 ? " (BMP280 alt?)" :
                (addr >= 0x48 && addr <= 0x4B) ? " (ADS1115? sun sensor)" :
                "";
            ESP_LOGI(TAG, "  0x%02X ACK%s", addr, name);
            if (addr == 0x68 || addr == 0x69) saw_mpu = true;
            found++;
        }
    }
    if (found == 0)
        ESP_LOGW(TAG, "  NOTHING on the bus — check 3V3, GND, SDA/SCL swap, and 4.7k pull-ups.");
    else if (found == 1 && saw_mpu)
        ESP_LOGW(TAG, "  Only the MPU answered. On GY-87/HW-123 10-DoF boards the HMC5883L "
                      "and BMP180 hang off the MPU's aux I2C (XDA/XCL) and stay invisible "
                      "until BYPASS_EN is set — that is done during MPU init, see the "
                      "re-scan below.");
}


/* Electrical state of SDA/SCL *before* the I2C driver claims the pins.
   An idle I2C bus is held HIGH by pull-ups, so "nothing answered" has three
   very different causes that the address scan cannot tell apart. Reading each
   pin twice — once with the internal pull-up, once with the internal pull-down
   — separates them, because only an external connection can win against our
   own resistor:

     pu=1 pd=1   held HIGH externally: the sensor's pull-up is present and
                 powered, so the wiring to the ESP32 is good
     pu=1 pd=0   floating: the pin only follows whichever resistor we enable,
                 i.e. NOTHING is electrically attached to this pin
     pu=0 pd=0   held LOW externally: a short to ground, a swapped wire, or a
                 device that locked the bus mid-transaction

   This is the same trick heltec_link_task uses to spot a driven UART line. */
static void i2c_line_check(void)
{
    const int pins[2]      = { I2C0_SDA_GPIO, I2C0_SCL_GPIO };
    const char *names[2]   = { "SDA", "SCL" };
    int floating = 0, low = 0;

    for (int i = 0; i < 2; i++) {
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << pins[i],
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        gpio_config(&io);
        vTaskDelay(pdMS_TO_TICKS(20));
        int pu = gpio_get_level(pins[i]);

        io.pull_up_en   = GPIO_PULLUP_DISABLE;
        io.pull_down_en = GPIO_PULLDOWN_ENABLE;
        gpio_config(&io);
        vTaskDelay(pdMS_TO_TICKS(20));
        int pd = gpio_get_level(pins[i]);

        const char *verdict = (pu && pd) ? "held HIGH externally (pull-up present, wiring OK)"
                            : (pu && !pd) ? "FLOATING — nothing attached to this pin"
                            : (!pu && !pd) ? "held LOW externally (short, or a stuck device)"
                            : "unstable";
        ESP_LOGW(TAG, "  %s (GPIO%d): pullup=%d pulldown=%d -> %s",
                 names[i], pins[i], pu, pd, verdict);
        if (pu && !pd) floating++;
        if (!pu && !pd) low++;

        /* Leave the pin as a plain input; i2c_param_config reconfigures it. */
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&io);
    }

    if (floating == 2)
        ESP_LOGE(TAG, "  BOTH lines float: the sensor is not electrically connected to "
                      "the ESP32 at all, or its 3V3/GND is missing so its pull-ups are dead. "
                      "Check GND first — I2C cannot work without a common ground.");
    else if (floating == 1)
        ESP_LOGE(TAG, "  One line floats and one does not: a single broken/misplaced wire.");
    else if (low)
        ESP_LOGE(TAG, "  A line is stuck LOW — unplug the sensor and re-check; if it stays "
                      "low the short is in the harness, not the chip.");
    else
        ESP_LOGI(TAG, "  Both lines idle HIGH: the bus is electrically healthy, so a silent "
                      "scan means the devices themselves are not answering (power or address).");
}

/* High-rate ADCS logging (Tasks 7-10): one burst read of the BNO055 data
   block 0x08..0x35 — accel, mag, gyro, Euler, quaternion, linear accel,
   gravity, temperature, calibration status — all from the same fusion cycle.
   The legacy I2C driver serialises access per port, so this is safe to call
   while the 1 Hz sensor task is running. */
bool i2c_sensors_bno_read_block(uint8_t out[BNO055_BLOCK_LEN])
{
    if (!(s_present & SENSOR_OK_BNO055)) return false;
    return reg_read(I2C0_PORT, s_bno_addrs[bno_first_ok()], 0x08, out, BNO055_BLOCK_LEN) == ESP_OK;
}

bool i2c_sensors_init(void)
{
    ESP_LOGW(TAG, "I2C0 line check before driver install:");
    i2c_line_check();

    if (!bus_init(I2C0_PORT, I2C0_SDA_GPIO, I2C0_SCL_GPIO, I2C0_FREQ_HZ)) {
        ESP_LOGE(TAG, "I2C0 bus init failed (SDA=%d SCL=%d)", I2C0_SDA_GPIO, I2C0_SCL_GPIO);
        return false;
    }

    /* The BNO055 needs ~650 ms after power-on before it answers on I2C.
       Wait first so the scan reflects the true bus, not a half-booted one. */
    vTaskDelay(pdMS_TO_TICKS(750));
    i2c_bus_scan();   /* diagnostic: see exactly what's on the bus */

    /* Explicit BNO055 reachability check, separate from its driver init, so
       "green LED but no data" is unambiguous: does 0x28/0x29 ACK at all? */
    bool b28 = dev_probe(I2C0_PORT, 0x28), b29 = dev_probe(I2C0_PORT, 0x29);
    if (b28 || b29)
        ESP_LOGI(TAG, "BNO055 bus check: 0x28 %s, 0x29 %s (two are flown, averaged)",
                 b28 ? "ACK" : "absent", b29 ? "ACK" : "absent");
    else
        ESP_LOGW(TAG, "BNO055: NO ACK at 0x28 or 0x29. Power LED only proves VCC — "
                      "SDA(->GPIO21), SCL(->GPIO22) or GND is not connected to the ESP32. "
                      "Also confirm the board's SDA/SCL aren't swapped.");

    s_present = 0;

    /* MPU first — on a GY-87/HW-123 it is the gateway to the magnetometer and
       the BMP180, so neither can be probed until its aux bus is bridged. */
    s_present |= imu_init();

    /* Second scan, so the log shows exactly what the bypass revealed. */
    ESP_LOGI(TAG, "Re-scanning I2C0 after MPU aux-bus bypass:");
    i2c_bus_scan();

    for (int i = 0; i < BNO_MAX; i++) {
        bno_select(i);
        s_bno[i].ok = dev_probe(I2C0_PORT, BNO055_ADDR) && bno055_init();
    }
    bno_select(bno_first_ok());
    if (bno_count()) s_present |= SENSOR_OK_BNO055;
    ESP_LOGI(TAG, "BNO055: %d of %d online (0x28 %s, 0x29 %s)%s", bno_count(), BNO_MAX,
             s_bno[0].ok ? "ok" : "absent", s_bno[1].ok ? "ok" : "absent",
             bno_count() > 1 ? " - outputs averaged" : "");
    if (mag_init())     s_present |= SENSOR_OK_MAG;
    if (bmp180_init())  s_present |= SENSOR_OK_BMP180;
    if (ads1115_init()) s_present |= SENSOR_OK_ADS1115;

    ESP_LOGI(TAG, "I2C0 sensor init result: BNO055=%d IMU1=%d IMU2=%d MAG=%d BMP180=%d ADS1115=%d",
             !!(s_present & SENSOR_OK_BNO055), !!(s_present & SENSOR_OK_MPU9250),
             !!(s_present & SENSOR_OK_IMU2),
             !!(s_present & SENSOR_OK_MAG),    !!(s_present & SENSOR_OK_BMP180),
             !!(s_present & SENSOR_OK_ADS1115));
    for (int i = 0; i < IMU_SLOTS; i++)
        if (s_imu_addr[i])
            ESP_LOGI(TAG, "  IMU slot %d = %s at 0x%02X", i,
                     imu_variant_name(s_imu_who[i]), s_imu_addr[i]);
    if (s_present == 0)
        pus_event(PUS_SEV_HIGH, PUS_EVT_I2C_BUS_FAULT, 0, 0);
    if (s_present == 0)
        ESP_LOGE(TAG, "No I2C device answered on SDA=%d SCL=%d — the WHOLE bus is "
                 "silent, so suspect shared wiring (3V3, GND, SDA, SCL) rather "
                 "than any single sensor. Also report the sun sensor as absent.",
                 I2C0_SDA_GPIO, I2C0_SCL_GPIO);
    return s_present != 0;
}

void i2c_sensors_read(imu_baro_reading_t *out)
{
    memset(out, 0, sizeof(*out));

    if (s_bno_mag_resample) {
        s_bno_mag_resample = false;
        for (int i = 0; i < BNO_MAX; i++)
            if (s_bno[i].ok) { bno_select(i); bno055_sample_mag_now(); }
    }

    /* Re-probe every absent I2C0 sensor at most once per ~10 s, so a device
       that comes back — rail recovered, wire re-seated, aux bypass finally
       taking — is picked up without a reflash. Rate-limited because the
       BNO055 failure path can take ~1.2 s and must not run every cycle.

       The per-sensor "not wired" hints were already printed once at boot;
       silence them during retries so the console stays readable, and log
       only the recoveries. */
    static const uint16_t all_i2c0 = SENSOR_OK_BNO055 | SENSOR_OK_MPU9250 |
                                    SENSOR_OK_MAG    | SENSOR_OK_BMP180 |
                                    SENSOR_OK_ADS1115;
    static uint32_t last_retry = 0;
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;

    if (((s_present & all_i2c0) != all_i2c0 || bno_count() < BNO_MAX) && (now - last_retry) > 10000) {
        last_retry = now;
        uint8_t before = s_present;

        esp_log_level_set(TAG, ESP_LOG_ERROR);
        /* MPU first again: it gates the mag and the baro on GY-87 boards. */
        if ((s_present & (SENSOR_OK_MPU9250 | SENSOR_OK_IMU2)) !=
            (SENSOR_OK_MPU9250 | SENSOR_OK_IMU2))
            s_present |= imu_init();
        for (int i = 0; i < BNO_MAX; i++) {
            if (s_bno[i].ok) continue;
            bno_select(i);
            if (dev_probe(I2C0_PORT, BNO055_ADDR) && bno055_init()) {
                s_bno[i].ok = true;
                ESP_LOGW(TAG, "BNO055 at 0x%02X back online (%d averaged)", s_bno_addrs[i], bno_count());
            }
        }
        bno_select(bno_first_ok());
        if (bno_count()) s_present |= SENSOR_OK_BNO055;
        if (!(s_present & SENSOR_OK_MAG) && mag_init())
            s_present |= SENSOR_OK_MAG;
        if (!(s_present & SENSOR_OK_BMP180) && bmp180_init())
            s_present |= SENSOR_OK_BMP180;
        if (!(s_present & SENSOR_OK_ADS1115) && ads1115_init())
            s_present |= SENSOR_OK_ADS1115;
        esp_log_level_set(TAG, ESP_LOG_INFO);

        uint8_t gained = s_present & ~before;
        if (gained) pus_event(PUS_SEV_INFO, PUS_EVT_SENSOR_RECOVERED, gained, s_present);
        if (gained)
            ESP_LOGI(TAG, "Sensor retry RECOVERED:%s%s%s%s (present now 0x%02X)",
                     (gained & SENSOR_OK_BNO055)  ? " BNO055"  : "",
                     (gained & SENSOR_OK_MPU9250) ? " IMU1"    : "",
                     (gained & SENSOR_OK_MAG)     ? " MAG"     : "",
                     (gained & SENSOR_OK_BMP180)  ? " BMP180"  : "",
                     s_present);
    }

    /* Tolerate a few transient read failures before dropping the BNO — it
       can NAK a single burst under load without being truly gone. */
    /* Every BNO055 that answers is read and the results are averaged. Quaternions: q and -q are the
       same attitude, so each is sign-aligned with the first before summing, then renormalised. */
    uint16_t bno_mag_age = 0;
    if (s_present & SENSOR_OK_BNO055) {
        imu_baro_reading_t t;
        float q[4] = {0}, q0[4] = {0}, acc[3] = {0}, gyr[3] = {0}, mag[3] = {0}, tmp = 0;
        int n = 0;
        uint32_t now_s = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
        for (int i = 0; i < BNO_MAX; i++) {
            if (!s_bno[i].ok) continue;
            bno_select(i);
            memset(&t, 0, sizeof t);
            if (!bno055_read(&t)) {
                if (++s_bno[i].fail >= 3) {
                    s_bno[i].ok = false;
                    s_bno[i].fail = 0;
                    ESP_LOGW(TAG, "BNO055 at 0x%02X lost - %d left in the average", s_bno_addrs[i], bno_count());
                    pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_BNO055, s_bno_addrs[i]);
                }
                continue;
            }
            s_bno[i].fail = 0;
            if (t.bno_mag_x == 0 && t.bno_mag_y == 0 && t.bno_mag_z == 0) {   /* fusion hides MAG_DATA */
                t.bno_mag_x = s_bno_mag_last[0]; t.bno_mag_y = s_bno_mag_last[1]; t.bno_mag_z = s_bno_mag_last[2];
            }
            float qi[4] = { t.quat_w, t.quat_x, t.quat_y, t.quat_z };
            if (n == 0) memcpy(q0, qi, sizeof q0);
            float sg = (qi[0]*q0[0] + qi[1]*q0[1] + qi[2]*q0[2] + qi[3]*q0[3]) < 0 ? -1.0f : 1.0f;
            for (int k = 0; k < 4; k++) q[k] += sg * qi[k];
            acc[0] += t.bno_accel_x; acc[1] += t.bno_accel_y; acc[2] += t.bno_accel_z;
            gyr[0] += t.bno_gyro_x;  gyr[1] += t.bno_gyro_y;  gyr[2] += t.bno_gyro_z;
            mag[0] += t.bno_mag_x;   mag[1] += t.bno_mag_y;   mag[2] += t.bno_mag_z;
            tmp += t.bno_temp_c;
            uint16_t age = (uint16_t)(now_s - s_bno_mag_age_s);
            if (age > bno_mag_age) bno_mag_age = age;
            n++;
        }
        if (n) {
            float qn = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
            if (qn < 1.0f) qn = 1.0f;
            out->quat_w = (int16_t)lroundf(q[0] / qn * 16384.0f); out->quat_x = (int16_t)lroundf(q[1] / qn * 16384.0f);
            out->quat_y = (int16_t)lroundf(q[2] / qn * 16384.0f); out->quat_z = (int16_t)lroundf(q[3] / qn * 16384.0f);
            out->bno_accel_x = (int16_t)lroundf(acc[0] / n); out->bno_accel_y = (int16_t)lroundf(acc[1] / n);
            out->bno_accel_z = (int16_t)lroundf(acc[2] / n);
            out->bno_gyro_x = (int16_t)lroundf(gyr[0] / n);  out->bno_gyro_y = (int16_t)lroundf(gyr[1] / n);
            out->bno_gyro_z = (int16_t)lroundf(gyr[2] / n);
            out->bno_mag_x = (int16_t)lroundf(mag[0] / n);   out->bno_mag_y = (int16_t)lroundf(mag[1] / n);
            out->bno_mag_z = (int16_t)lroundf(mag[2] / n);
            out->bno_temp_c = (int8_t)lroundf(tmp / n);
        }
        out->bno_count = (uint8_t)n;
        bno_select(bno_first_ok());
        if (!bno_count()) {
            s_present &= ~SENSOR_OK_BNO055;
            pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_BNO055, s_present);
        }
    }
    static uint8_t imu2_fail_streak = 0;
    if (s_present & SENSOR_OK_IMU2) {
        if (imu2_read(out)) {
            imu2_fail_streak = 0;
        } else if (++imu2_fail_streak >= 3) {
            s_present &= ~SENSOR_OK_IMU2;
            s_imu_addr[1] = 0; s_imu_who[1] = 0;
            imu2_fail_streak = 0;
            pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_IMU2, s_present);
        }
    }
    static uint8_t mpu_fail_streak = 0;
    if (s_present & SENSOR_OK_MPU9250) {
        if (mpu9250_read(out)) {
            mpu_fail_streak = 0;
        } else if (++mpu_fail_streak >= 3) {
            s_present &= ~SENSOR_OK_MPU9250;
            s_imu_addr[0] = 0; s_imu_who[0] = 0;
            mpu_fail_streak = 0;
            pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_MPU9250, s_present);
        }
    }
    if ((s_present & SENSOR_OK_MAG) && !mag_read(out)) {
        s_present &= ~SENSOR_OK_MAG;
        pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_MAG, s_present);
    }
    if ((s_present & SENSOR_OK_BMP180) && !bmp180_read(out)) {
        s_present &= ~SENSOR_OK_BMP180;
        pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_BMP180, s_present);
    }

    static uint8_t ads_fail_streak = 0;
    if (s_present & SENSOR_OK_ADS1115) {
        if (ads1115_read(out)) {
            ads_fail_streak = 0;
        } else if (++ads_fail_streak >= 3) {
            s_present &= ~SENSOR_OK_ADS1115;
            s_ads_addr = 0;
            ads_fail_streak = 0;
            pus_event(PUS_SEV_MEDIUM, PUS_EVT_SENSOR_LOST, SENSOR_OK_ADS1115, s_present);
        }
    }

    /* Fusion hides MAG_DATA, so publish the last AMG sample instead of the
       zeros the registers return. Its age is downlinked alongside so nobody
       mistakes a ten-minute-old field reading for a live one. */
    out->bno_mag_age_s = bno_mag_age;           /* oldest field sample among the averaged BNO055s */

    /* Publish which part is in each IMU slot so the ground names the chip
       instead of assuming every MPU is the same one. */
    for (int i = 0; i < IMU_SLOTS; i++) {
        out->imu_addr[i] = s_imu_addr[i];
        out->imu_who[i]  = s_imu_who[i];
    }

    out->present = (uint8_t)(s_present & 0xFF)
                 | (s_mag_is_qmc ? SENSOR_MAG_IS_QMC : 0)
                 | (s_bno_absolute_heading ? SENSOR_HEADING_ABS : 0);
}

void i2c_sensors_request_mag_sample(void) { s_bno_mag_resample = true; }

/* Drop out of fusion just long enough to read the magnetometer, then restore
   the mode. Costs ~600 ms of attitude and resets the fusion's calibration, so
   it happens only when the ground asks for it. */
static void bno055_sample_mag_now(void)
{
    if (!(s_present & SENSOR_OK_BNO055)) return;
    uint8_t mb[6] = {0};
    int nz = 0;
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(30));
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_AMG);
    vTaskDelay(pdMS_TO_TICKS(120));
    for (int i = 0; i < 8; i++) {
        if (reg_read(I2C0_PORT, BNO055_ADDR, BNO055_REG_MAG_X_L, mb, 6) == ESP_OK) {
            int16_t mx = (int16_t)((mb[1]<<8)|mb[0]);
            int16_t my = (int16_t)((mb[3]<<8)|mb[2]);
            int16_t mz = (int16_t)((mb[5]<<8)|mb[4]);
            if (mx || my || mz) {
                s_bno_mag_last[0]=mx; s_bno_mag_last[1]=my; s_bno_mag_last[2]=mz;
                nz++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(30));
    reg_write(I2C0_PORT, BNO055_ADDR, BNO055_REG_OPR_MODE,
              s_bno_chosen ? s_bno_chosen : BNO055_MODE_IMU);
    vTaskDelay(pdMS_TO_TICKS(200));
    s_bno_mag_age_s = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
    ESP_LOGI(TAG, "BNO055 on-demand mag sample: %d/8 non-zero -> [%d %d %d] "
                  "(fusion restored, calibration will re-converge)",
             nz, s_bno_mag_last[0], s_bno_mag_last[1], s_bno_mag_last[2]);
    pus_event(PUS_SEV_INFO, PUS_EVT_MAG_SAMPLED,
              (uint16_t)s_bno_mag_last[0], (uint16_t)s_bno_mag_last[1]);
}

void i2c_sensors_force_reinit(uint16_t sensor_bitmap)
{
    /* Just clear the presence bits: the periodic retry in i2c_sensors_read()
       re-probes anything missing within 10 s, so this needs no separate
       re-init path that could race the sensor task. */
    /* Was 0x0F, which silently ignored bits 4-7 and so made the sun sensor
       unresettable from the ground. 0x18F: the four original sensors, ADS1115
       on bit 7, and the second IMU on bit 8. Bits 5-6 stay excluded — they are
       chip-variant and heading-reference flags, not devices. */
    s_present &= (uint16_t)~(sensor_bitmap & 0x18F);
    if (sensor_bitmap & SENSOR_OK_ADS1115) s_ads_addr = 0;
    if (sensor_bitmap & SENSOR_OK_MAG) mag_cal_reset();      /* also restarts hard-iron calibration */
    if (sensor_bitmap & SENSOR_OK_MPU9250) { s_imu_addr[0] = 0; s_imu_who[0] = 0; }
    if (sensor_bitmap & SENSOR_OK_IMU2)    { s_imu_addr[1] = 0; s_imu_who[1] = 0; }
    ESP_LOGI(TAG, "forced re-init of sensor bitmap 0x%03X (present now 0x%03X)",
             sensor_bitmap, s_present);
}
