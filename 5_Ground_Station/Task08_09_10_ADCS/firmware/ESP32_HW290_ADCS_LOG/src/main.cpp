/* ESP32 + HW-290 (GY-87) ADCS logger for Tasks 8, 9 and 10 on the bench.

   Prints the same CSV as the OBC's BNO055 logger (Task08_09_10_ADCS/adcs_lib.py columns) at 50 Hz on
   USB 115200, so the ground station's live view and the offline task8/9/10 scripts read it unchanged:
     t_us, acc_xyz [m/s2], mag_xyz [uT], gyr_xyz [deg/s] (RAW, bias not removed - Task 8 needs it),
     eul_heading/roll/pitch, qw qx qy qz, lia_xyz, grv_xyz, temp, cal_sys/gyr/acc/mag

   There is no BNO055 on the HW-290, so the reference attitude ("q") comes from a Mahony filter run here at
   100 Hz on the same sensors (bias-corrected gyro + accel + magnetometer). Say so when quoting results:
   Task 8 then measures raw-gyro drift against this fusion instead of the BNO055's.

   Frames: body = MPU6050 axes (z up when the board lies flat, parts up); world = x magnetic north, z up;
   ZYX Euler. Assumes the magnetometer axes match the MPU's (true on most GY-87 boards; check yours).
   Serial commands: 'b' re-measure gyro bias for the reference filter (hold still 2 s), 'h' print header. */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

static const int SDA_PIN = 21, SCL_PIN = 22;
static const float G0 = 9.80665f, KP = 2.0f, KI = 0.02f;
static const uint32_t PERIOD_US = 10000;               // 100 Hz filter, every 2nd sample printed

static uint8_t mpu = 0, mag = 0;
static enum { MAG_NONE, MAG_HMC, MAG_QMC, MAG_QMCP } magType = MAG_NONE;
static float q[4] = {1, 0, 0, 0}, eInt[3] = {0, 0, 0}, gBias[3] = {0, 0, 0}, lastMag[3] = {0, 0, 0};
static bool haveMag = false;
static uint32_t nextTick, prevTick, nOut = 0;

static bool wr(uint8_t a, uint8_t r, uint8_t v) { Wire.beginTransmission(a); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
static bool rd(uint8_t a, uint8_t r, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(a, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
static bool probe(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
static int16_t be(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static int16_t le(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }

static bool initSensors() {
  mpu = probe(0x68) ? 0x68 : probe(0x69) ? 0x69 : 0;
  if (!mpu) return false;
  wr(mpu, 0x6B, 0x80); delay(100);
  if (!(wr(mpu, 0x6B, 0x01) && wr(mpu, 0x1A, 0x03) && wr(mpu, 0x19, 0x09) && wr(mpu, 0x1B, 0x00) &&
        wr(mpu, 0x1C, 0x00) && wr(mpu, 0x6A, 0x00) && wr(mpu, 0x37, 0x02))) return false;   // +-250 dps, +-2 g, bypass on
  delay(50);
  uint8_t id = 0;
  if (probe(0x2C) && rd(0x2C, 0x00, &id, 1) && id == 0x80) {                 // QMC5883P: +-8 G, 200 Hz
    mag = 0x2C; magType = MAG_QMCP; wr(mag, 0x0B, 0x80); delay(20); wr(mag, 0x29, 0x06); wr(mag, 0x0B, 0x08); wr(mag, 0x0A, 0xCD);
  } else if (probe(0x0D)) {                                                   // QMC5883L: +-8 G, 200 Hz continuous
    mag = 0x0D; magType = MAG_QMC; wr(mag, 0x0A, 0x80); delay(10); wr(mag, 0x0B, 0x01); wr(mag, 0x09, 0x1D);
  } else if (probe(0x1E)) {                                                   // HMC5883L: 75 Hz, +-1.3 G
    mag = 0x1E; magType = MAG_HMC; wr(mag, 0x00, 0x78); wr(mag, 0x01, 0x20); wr(mag, 0x02, 0x00);
  }
  return true;
}

static bool readImu(float a[3], float g[3], float *tempC) {
  uint8_t b[14];
  if (!rd(mpu, 0x3B, b, 14)) return false;
  for (int i = 0; i < 3; i++) { a[i] = be(b + 2 * i) * G0 / 16384.0f; g[i] = be(b + 8 + 2 * i) / 131.0f; }
  *tempC = be(b + 6) / 340.0f + 36.53f;
  return true;
}

static bool readMag(float m[3]) {                                              // uT
  uint8_t st, b[6];
  switch (magType) {
    case MAG_QMC:
      if (!rd(mag, 0x06, &st, 1) || !(st & 1) || !rd(mag, 0x00, b, 6)) return false;
      for (int i = 0; i < 3; i++) m[i] = le(b + 2 * i) / 30.0f;              // 3000 LSB/G at +-8 G
      return true;
    case MAG_QMCP:
      if (!rd(mag, 0x09, &st, 1) || !(st & 1) || !rd(mag, 0x01, b, 6)) return false;
      for (int i = 0; i < 3; i++) m[i] = le(b + 2 * i) / 37.5f;              // 3750 LSB/G at +-8 G
      return true;
    case MAG_HMC: {
      if (!rd(mag, 0x09, &st, 1) || !(st & 1) || !rd(mag, 0x03, b, 6)) return false;
      int16_t x = be(b), z = be(b + 2), y = be(b + 4);                        // register order X, Z, Y
      if (x == -4096 || y == -4096 || z == -4096) return false;
      m[0] = x * 100.0f / 1090; m[1] = y * 100.0f / 1090; m[2] = z * 100.0f / 1090;
      return true;
    }
    default: return false;
  }
}

static void qmul(const float a[4], const float b[4], float o[4]) {
  o[0] = a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3]; o[1] = a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
  o[2] = a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1]; o[3] = a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}
static void rot(const float qq[4], const float v[3], float o[3], bool inverse) {   // q v q*  or  q* v q
  float c[4] = {qq[0], -qq[1], -qq[2], -qq[3]}, p[4] = {0, v[0], v[1], v[2]}, t[4], r[4];
  if (inverse) { qmul(c, p, t); qmul(t, qq, r); } else { qmul(qq, p, t); qmul(t, c, r); }
  o[0] = r[1]; o[1] = r[2]; o[2] = r[3];
}
static void cross(const float a[3], const float b[3], float o[3]) { o[0] = a[1]*b[2]-a[2]*b[1]; o[1] = a[2]*b[0]-a[0]*b[2]; o[2] = a[0]*b[1]-a[1]*b[0]; }
static bool unit3(float v[3]) { float n = sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); if (n < 1e-6f) return false; for (int i = 0; i < 3; i++) v[i] /= n; return true; }

static void mahony(const float a[3], const float gDps[3], const float *m, float dt) {
  float an[3] = {a[0], a[1], a[2]}, e[3] = {0, 0, 0}, up[3] = {0, 0, 1}, v[3], c[3];
  if (unit3(an)) { rot(q, up, v, true); cross(an, v, c); for (int i = 0; i < 3; i++) e[i] += c[i]; }
  if (m) {
    float mn[3] = {m[0], m[1], m[2]}, h[3], b[3], w[3];
    if (unit3(mn)) { rot(q, mn, h, false); b[0] = sqrtf(h[0]*h[0]+h[1]*h[1]); b[1] = 0; b[2] = h[2]; rot(q, b, w, true); cross(mn, w, c); for (int i = 0; i < 3; i++) e[i] += c[i]; }
  }
  float om[4] = {0, 0, 0, 0}, d[4];
  for (int i = 0; i < 3; i++) { eInt[i] += KI * e[i] * dt; om[i + 1] = (gDps[i] - gBias[i]) * DEG_TO_RAD + KP * e[i] + eInt[i]; }
  qmul(q, om, d);
  float n = 0; for (int i = 0; i < 4; i++) { q[i] += 0.5f * dt * d[i]; n += q[i] * q[i]; }
  n = sqrtf(n); for (int i = 0; i < 4; i++) q[i] /= n;
}

static void header() {
  Serial.println("# ESP32_HW290_ADCS_LOG: reference attitude = onboard Mahony filter (no BNO055 on this board)");
  Serial.println("t_us,acc_x,acc_y,acc_z,mag_x,mag_y,mag_z,gyr_x,gyr_y,gyr_z,eul_heading,eul_roll,eul_pitch,qw,qx,qy,qz,"
                 "lia_x,lia_y,lia_z,grv_x,grv_y,grv_z,temp,cal_sys,cal_gyr,cal_acc,cal_mag");
}

static void measureBias() {
  Serial.println("# hold still: measuring gyro bias for the reference filter (2 s)");
  float s[3] = {0, 0, 0}, a[3], g[3], t; int n = 0;
  for (int k = 0; k < 200; k++) { if (readImu(a, g, &t)) { for (int i = 0; i < 3; i++) s[i] += g[i]; n++; } delay(10); }
  if (n) for (int i = 0; i < 3; i++) gBias[i] = s[i] / n;
  for (int i = 0; i < 3; i++) eInt[i] = 0;
  Serial.printf("# gyro bias %.3f %.3f %.3f deg/s (removed for the reference only; gyr_* stays raw)\n", gBias[0], gBias[1], gBias[2]);
}

void setup() {
  Serial.begin(115200); delay(800);
  Wire.begin(SDA_PIN, SCL_PIN); Wire.setClock(400000);
  if (!initSensors()) { Serial.println("# MPU6050 not found on SDA 21 / SCL 22"); while (true) delay(1000); }
  Serial.printf("# MPU6050 at 0x%02X, magnetometer %s\n", mpu, magType == MAG_QMCP ? "QMC5883P" : magType == MAG_QMC ? "QMC5883L" : magType == MAG_HMC ? "HMC5883L" : "none (yaw reference will drift)");
  measureBias();
  float a[3], g[3], t;                                                         // start level from gravity
  if (readImu(a, g, &t)) { float r = atan2f(a[1], a[2]), p = atan2f(-a[0], sqrtf(a[1]*a[1]+a[2]*a[2]));
    q[0] = cosf(r/2)*cosf(p/2); q[1] = sinf(r/2)*cosf(p/2); q[2] = cosf(r/2)*sinf(p/2); q[3] = -sinf(r/2)*sinf(p/2); }
  header();
  prevTick = micros(); nextTick = prevTick + PERIOD_US;
}

void loop() {
  while (Serial.available()) { char c = Serial.read(); if (c == 'b') { measureBias(); header(); } else if (c == 'h') header(); prevTick = micros(); nextTick = prevTick + PERIOD_US; }
  uint32_t now = micros();
  if ((int32_t)(now - nextTick) < 0) return;
  nextTick += PERIOD_US;
  if ((int32_t)(now - nextTick) >= 0) nextTick = now + PERIOD_US;
  float dt = (now - prevTick) * 1e-6f; prevTick = now;
  if (dt <= 0 || dt > 0.05f) return;
  float a[3], g[3], tC, m[3];
  if (!readImu(a, g, &tC)) return;
  if (readMag(m)) { for (int i = 0; i < 3; i++) lastMag[i] = m[i]; haveMag = true; }
  mahony(a, g, haveMag ? lastMag : nullptr, dt);
  if (++nOut % 2) return;                                                      // 50 Hz CSV
  float roll = atan2f(2*(q[0]*q[1]+q[2]*q[3]), 1-2*(q[1]*q[1]+q[2]*q[2])) * RAD_TO_DEG;
  float pitch = asinf(fmaxf(-1, fminf(1, 2*(q[0]*q[2]-q[3]*q[1])))) * RAD_TO_DEG;
  float yaw = atan2f(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3])) * RAD_TO_DEG;
  float up[3] = {0, 0, G0}, grv[3]; rot(q, up, grv, true);
  Serial.printf("%lu,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,3,3,%d\n",
    (unsigned long)now, a[0], a[1], a[2], lastMag[0], lastMag[1], lastMag[2], g[0], g[1], g[2], yaw, roll, pitch,
    q[0], q[1], q[2], q[3], a[0]-grv[0], a[1]-grv[1], a[2]-grv[2], grv[0], grv[1], grv[2], tC, haveMag ? 3 : 1, haveMag ? 3 : 0);
}
