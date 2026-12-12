/* ESP32 + HW-290 / GY-87 (MPU6050 + HMC5883L/QMC5883L/QMC5883P).
   Quaternion complementary fusion at 100 Hz; CSV logging at 50 Hz.
   c: magnetometer calibration (30 s); r: stationary north/level reference;
   d: synthetic +/-90 degree Euler demonstration; i: diagnostics/I2C scan.
   Uses only Arduino/Wire and the supplied AttitudeMath.h.
*/
#include <Arduino.h>
#include <Wire.h>
#include "AttitudeMath.h"

constexpr int SDA_PIN=21, SCL_PIN=22;
constexpr uint32_t PERIOD_US=10000;
constexpr uint32_t SERIAL_BAUD=115200;
constexpr double K_ACCEL=2.0, K_MAG=1.0;
// For the user's reported pose: MPU +Z is down. Verify +X forward/+Y right.
const Quat Q_SB={1,0,0,0}; // BODY -> MPU sensor coordinates
// Magnetometer chip axes may differ from MPU axes. Set this independently.
// Default assumes both chip coordinate systems coincide; verify on your PCB.
const Quat Q_MB={1,0,0,0}; // BODY -> magnetometer coordinates; verify separately

uint8_t mpuAddress=0, magAddress=0;
bool qmc=false, qmcP=false, magCalibrated=false, ready=false;
Quat qNB={1,0,0,0}; // body -> NED
Vec3 gyroBias={0,0,0}, magOffset={0,0,0}, magScale={1,1,1};
Vec3 fieldN={1,0,0};
double referenceFieldNorm=1;
double referenceAccelNorm=GRAVITY; // screening baseline, NOT acceleration calibration
uint32_t nextTick=0, previousTick=0;
unsigned logDivider=0;

Vec3 plusV(Vec3 a,Vec3 b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
Vec3 crossV(Vec3 a,Vec3 b) {
  return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
bool probe(uint8_t address) {
  Wire.beginTransmission(address); return Wire.endTransmission()==0;
}
bool writeReg(uint8_t address,uint8_t reg,uint8_t value) {
  Wire.beginTransmission(address); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission()==0;
}
bool readRegs(uint8_t address,uint8_t reg,uint8_t *data,uint8_t count) {
  Wire.beginTransmission(address); Wire.write(reg);
  if (Wire.endTransmission(false)!=0) return false;
  if (Wire.requestFrom(address,count)!=count) return false;
  for (uint8_t i=0;i<count;++i) data[i]=Wire.read();
  return true;
}
int16_t big16(const uint8_t *p) { return (int16_t)((uint16_t)p[0]<<8|p[1]); }
int16_t little16(const uint8_t *p) { return (int16_t)((uint16_t)p[1]<<8|p[0]); }

bool readIMU(Vec3 &accelB,Vec3 &gyroB) {
  uint8_t b[14];
  if (!readRegs(mpuAddress,0x3B,b,14)) return false;
  Vec3 a={big16(b)*GRAVITY/16384.0,big16(b+2)*GRAVITY/16384.0,big16(b+4)*GRAVITY/16384.0};
  Vec3 g={big16(b+8)*PI_D/(180*131.0),big16(b+10)*PI_D/(180*131.0),big16(b+12)*PI_D/(180*131.0)};
  accelB=rotate(conjugate(Q_SB),a); // specific force, m/s^2
  gyroB=rotate(conjugate(Q_SB),g);  // body angular velocity, rad/s
  return true;
}

bool readMagRaw(Vec3 &m) {
  if (!magAddress) return false;
  uint8_t status,b[6];
  if (qmc || qmcP) {
    uint8_t statusReg=qmcP ? 0x09 : 0x06;
    uint8_t dataReg=qmcP ? 0x01 : 0x00;
    if (!readRegs(magAddress,statusReg,&status,1) || !(status&1) || (status&2)) return false;
    if (!readRegs(magAddress,dataReg,b,6)) return false;
    m={(double)little16(b),(double)little16(b+2),(double)little16(b+4)};
  } else {
    if (!readRegs(magAddress,0x09,&status,1) || !(status&1)) return false;
    if (!readRegs(magAddress,0x03,b,6)) return false;
    // HMC register order is X,Z,Y; QMC is X,Y,Z.
    int16_t x=big16(b),z=big16(b+2),y=big16(b+4);
    if (x==-4096 || y==-4096 || z==-4096) return false;
    m={(double)x,(double)y,(double)z};
  }
  return norm(m)>1;
}
Vec3 calibratedMag(Vec3 raw) {
  Vec3 corrected={(raw.x-magOffset.x)*magScale.x,
                  (raw.y-magOffset.y)*magScale.y,
                  (raw.z-magOffset.z)*magScale.z};
  return rotate(conjugate(Q_MB),corrected);
}

void scanI2C() {
  Serial.println("# I2C scan (after MPU bypass):");
  unsigned found=0;
  for (uint8_t address=1;address<127;++address) {
    if (probe(address)) { Serial.printf("# I2C address 0x%02X\n",(unsigned)address); ++found; }
  }
  if (!found) Serial.println("# No I2C devices responded.");
  if (probe(0x2C)) {
    uint8_t id;
    Serial.println(qmcP ? "# 0x2C compass driver active." : "# 0x2C device present; check ID and initialization.");
    if (readRegs(0x2C,0x00,&id,1)) Serial.printf("# 0x2C register 0x00 = 0x%02X\n",(unsigned)id);
  }
}

void printIMUDiagnostic(Vec3 a,Vec3 g) {
  double an=norm(a);
  double tilt=an>0 ? acos(clampUnit(-a.z/an))*180/PI_D : NAN;
  Serial.printf("# BODY accel m/s2: x=%.3f y=%.3f z=%.3f norm=%.3f\n",a.x,a.y,a.z,an);
  Serial.printf("# BODY gyro deg/s: x=%.3f y=%.3f z=%.3f norm=%.3f\n",
    g.x*180/PI_D,g.y*180/PI_D,g.z*180/PI_D,norm(g)*180/PI_D);
  Serial.printf("# Mapped body tilt from level = %.2f deg; expected accel=(0,0,-9.81).\n",tilt);
  Vec3 sensorA=rotate(Q_SB,a);
  Serial.printf("# SENSOR accel m/s2: x=%.3f y=%.3f z=%.3f\n",sensorA.x,sensorA.y,sensorA.z);
}

void diagnostics() {
  scanI2C();
  const uint8_t registers[]={0x75,0x6B,0x6C,0x1A,0x19,0x1B,0x1C,0x6A,0x37};
  for (uint8_t reg:registers) {
    uint8_t value;
    if (readRegs(mpuAddress,reg,&value,1))
      Serial.printf("# MPU reg 0x%02X = 0x%02X\n",(unsigned)reg,(unsigned)value);
    else Serial.printf("# MPU reg 0x%02X READ FAILED\n",(unsigned)reg);
  }
  Serial.println("# Hold board still while these 10 samples are collected:");
  for (unsigned i=0;i<10;++i) {
    Vec3 a,g;
    if (readIMU(a,g)) printIMUDiagnostic(a,g);
    else Serial.println("# MPU sample READ FAILED: check wiring/power/I2C.");
    Vec3 m;
    if (readMagRaw(m)) Serial.printf("# MAG raw counts: x=%.0f y=%.0f z=%.0f\n",m.x,m.y,m.z);
    else if (magAddress) Serial.println("# MAG: no fresh valid sample on this read.");
    delay(100);
  }
}

bool beginSensors() {
  if (probe(0x68)) mpuAddress=0x68;
  else if (probe(0x69)) mpuAddress=0x69;
  else return false;
  uint8_t who;
  if (!readRegs(mpuAddress,0x75,&who,1) || who!=0x68) return false;
  if (!writeReg(mpuAddress,0x6B,0x80)) return false; // reset
  delay(100);
  if (!writeReg(mpuAddress,0x6B,0x01) || // awake, gyro-X PLL
      !writeReg(mpuAddress,0x6C,0x00) ||
      !writeReg(mpuAddress,0x1A,0x03) || // DLPF ~44 Hz accel /42 Hz gyro
      !writeReg(mpuAddress,0x19,0x09) || // 1 kHz/(9+1)=100 Hz
      !writeReg(mpuAddress,0x1B,0x00) || // +/-250 degrees/s, 131 LSB/(deg/s)
      !writeReg(mpuAddress,0x1C,0x00) || // +/-2g, 16384 LSB/g
      !writeReg(mpuAddress,0x6A,0x00) || // disable MPU I2C master
      !writeReg(mpuAddress,0x37,0x02)) return false; // auxiliary I2C bypass
  delay(50);
  uint8_t compassId=0;
  if (probe(0x2C) && readRegs(0x2C,0x00,&compassId,1) && compassId==0x80) {
    magAddress=0x2C; qmcP=true;
    // QST QMC5883P register map: ID 00, XYZ 01..06, status 09.
    // Datasheet normal-mode sequence: XYZ signs, +/-8G, 200 Hz.
    if (!writeReg(magAddress,0x0B,0x80)) return false; // soft reset
    delay(20);
    if (!writeReg(magAddress,0x29,0x06) ||
        !writeReg(magAddress,0x0B,0x08) ||
        !writeReg(magAddress,0x0A,0xCD)) return false;
    Serial.println("# QMC5883P/HP5883-compatible compass detected at 0x2C, ID=0x80.");
  } else if (probe(0x0D)) {
    magAddress=0x0D; qmc=true;
    if (!writeReg(magAddress,0x0A,0x80)) return false;
    delay(10);
    if (!writeReg(magAddress,0x0B,0x01) || !writeReg(magAddress,0x09,0x1D)) return false;
    Serial.println("# QMC5883L detected at 0x0D.");
  } else if (probe(0x1E)) {
    magAddress=0x1E; qmc=false;
    // 8 averages, 75 Hz, normal measurement; +/-1.3 Gauss; continuous.
    if (!writeReg(magAddress,0x00,0x78) || !writeReg(magAddress,0x01,0x20) ||
        !writeReg(magAddress,0x02,0x00)) return false;
    Serial.println("# HMC5883L detected at 0x1E.");
  } else Serial.println("# No supported magnetometer; yaw will drift (6-axis mode).");
  delay(100);
  scanI2C();
  return true;
}

void calibrateMag() {
  if (!magAddress) { Serial.println("# No supported magnetometer."); return; }
  ready=false; magCalibrated=false;
  Serial.println("# Rotate through ALL orientations for 30 seconds, away from magnetic interference.");
  Vec3 lo={1e9,1e9,1e9},hi={-1e9,-1e9,-1e9},v;
  unsigned count=0; uint32_t start=millis();
  while (millis()-start<30000) {
    if (readMagRaw(v)) {
      lo={fmin(lo.x,v.x),fmin(lo.y,v.y),fmin(lo.z,v.z)};
      hi={fmax(hi.x,v.x),fmax(hi.y,v.y),fmax(hi.z,v.z)}; ++count;
    }
    delay(5);
  }
  Vec3 half=scale(sub(hi,lo),0.5);
  if (count<100 || half.x<50 || half.y<50 || half.z<50) {
    Serial.println("# Insufficient calibration coverage; repeat c."); return;
  }
  magOffset=scale(plusV(hi,lo),0.5);
  double mean=(half.x+half.y+half.z)/3;
  magScale={mean/half.x,mean/half.y,mean/half.z}; magCalibrated=true;
  Serial.printf("# Mag offset=%.3f,%.3f,%.3f; scale=%.6f,%.6f,%.6f\n",
    magOffset.x,magOffset.y,magOffset.z,magScale.x,magScale.y,magScale.z);
  Serial.println("# Approximate min/max calibration done. Send r at level/north pose.");
}

void header() {
  Serial.println("t_us,qNB_w,qNB_x,qNB_y,qNB_z,g_pred_x,g_pred_y,g_pred_z,g_accel_x,g_accel_y,g_accel_z,res_x,res_y,res_z,res_norm,gN_x,gN_y,gN_z,roll_deg,pitch_deg,yaw_deg,euler_gravity_error,euler_rate_gain,near_gimbal,accel_correction_used,mag_correction_used,quasi_static");
}

void captureReference() {
  if (magAddress && !magCalibrated) { Serial.println("# Send c and calibrate magnetometer first."); return; }
  Serial.println("# Hold stationary: +X north, +Y east, +Z down for 3 seconds.");
  Vec3 sumGyro={0,0,0},sumMag={0,0,0},sumAccel={0,0,0}; unsigned nMag=0;
  for (unsigned i=0;i<300;++i) {
    Vec3 a,g,m;
    if (!readIMU(a,g)) {
      Serial.println("# Reference rejected: MPU I2C read failed. Check power and wiring."); return;
    }
    double an=norm(a);
    bool badMagnitude=!isfinite(an) || an<8.5 || an>11.5;
    bool badGyro=!isfinite(norm(g)) || norm(g)>5*PI_D/180;
    bool badTilt=an<1 || -a.z/an<cos(10*PI_D/180);
    if (badMagnitude || badGyro || badTilt) {
      Serial.printf("# Reference rejected at sample %u; failed checks:\n",i);
      if (badMagnitude) Serial.println("# ACCEL MAGNITUDE: reference screening range is 8.5 to 11.5 m/s2.");
      if (badGyro) Serial.println("# GYRO SPEED: must be <=5 deg/s before bias calibration.");
      if (badTilt) Serial.println("# BODY AXES/LEVEL: body +Z must point down, within 10 degrees.");
      printIMUDiagnostic(a,g);
      Serial.println("# Previous reference, if any, retained. Send i for full diagnostics.");
      return;
    }
    sumGyro=plusV(sumGyro,g);
    sumAccel=plusV(sumAccel,a);
    if (readMagRaw(m)) { sumMag=plusV(sumMag,calibratedMag(m)); ++nMag; }
    delay(10);
  }
  Vec3 newField={1,0,0}; double newFieldNorm=1;
  if (magAddress) {
    if (nMag<20) { Serial.println("# Reference rejected: insufficient magnetometer data."); return; }
    Vec3 mean=scale(sumMag,1.0/nMag); newFieldNorm=norm(mean);
    if (newFieldNorm<1 || hypot(mean.x,mean.y)/newFieldNorm<0.1) {
      Serial.println("# Reference rejected: weak horizontal magnetic field."); return;
    }
    newField=scale(mean,1.0/newFieldNorm);
  }
  Vec3 meanAccel=scale(sumAccel,1.0/300);
  referenceAccelNorm=norm(meanAccel);
  Vec3 down=scale(meanAccel,-1.0/referenceAccelNorm);
  // Estimate initial tilt from averaged acceleration; user supplies north heading.
  // Bias/scale errors still affect this estimate and remain visible in residuals.
  double initialRoll=atan2(down.y,down.z);
  double initialPitch=asin(clampUnit(-down.x));
  qNB=fromEuler({initialRoll,initialPitch,0});
  gyroBias=scale(sumGyro,1.0/300);
  fieldN=rotate(qNB,newField); referenceFieldNorm=newFieldNorm; ready=true;
  Serial.printf("# Stationary accel norm=%.3f m/s2; physical gravity remains 9.810.\n",referenceAccelNorm);
  Serial.printf("# Initial accel-derived roll=%.2f pitch=%.2f deg; north heading supplied by user.\n",
    initialRoll*180/PI_D,initialPitch*180/PI_D);
  Serial.println("# Reference accepted.");
  if (!magAddress) Serial.println("# Running without compass: yaw is relative and will drift.");
  header();
}

void demo() {
  Serial.println("# DEMO,input_pitch,roll,pitch,yaw,gBx,gBy,gBz,euler_g_error,rate_gain,roll_rate,yaw_rate");
  const double pitches[]={-91,-90,-89,0,89,89.9,90,90.1,91};
  for (double p:pitches) {
    Quat q=fromEuler({0,p*PI_D/180,0}); EulerZYX e=toEuler(q);
    Vec3 g=rotate(conjugate(q),{0,0,GRAVITY});
    Vec3 rates=eulerRates(e,{0,0,PI_D/180});
    Serial.printf("# DEMO,%.2f,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f,%.8f,%.3f,%.3f,%.3f\n",
      p,e.roll*180/PI_D,e.pitch*180/PI_D,e.yaw*180/PI_D,g.x,g.y,g.z,
      norm(sub(g,gravityEuler(e))),eulerRateGain(e),rates.x*180/PI_D,rates.z*180/PI_D);
  }
  Serial.println("# Synthetic values: Euler rates become singular; quaternion gravity stays finite.");
}

void setup() {
  Serial.begin(SERIAL_BAUD); delay(1000);
  Wire.begin(SDA_PIN,SCL_PIN); Wire.setClock(100000);
  if (!beginSensors()) {
    Serial.println("# Sensor initialization failed: check wiring, power, chip ID and I2C address.");
    while (true) delay(1000);
  }
  Serial.println("# Serial Monitor must be set to 115200 baud.");
  Serial.println("# Commands: i=diagnostics, c=mag calibration, r=level/north reference, d=Euler demo.");
  demo(); previousTick=micros(); nextTick=previousTick+PERIOD_US;
}

void loop() {
  while (Serial.available()) {
    char c=Serial.read();
    if (c=='c' || c=='C') calibrateMag();
    if (c=='r' || c=='R') captureReference();
    if (c=='d' || c=='D') { demo(); if (ready) header(); }
    if (c=='i' || c=='I') { diagnostics(); if (ready) header(); }
    previousTick=micros(); nextTick=previousTick+PERIOD_US;
  }
  uint32_t now=micros();
  if ((int32_t)(now-nextTick)<0) return;
  nextTick+=PERIOD_US;
  if ((int32_t)(now-nextTick)>=0) nextTick=now+PERIOD_US;
  double dt=(uint32_t)(now-previousTick)*1e-6; previousTick=now;
  if (!ready) return;
  if (dt<=0 || dt>0.05) { Serial.println("# Timing gap; sample skipped."); return; }
  Vec3 a,g,rawM;
  if (!readIMU(a,g)) { Serial.println("# MPU read failed; sample skipped."); return; }
  g=sub(g,gyroBias);
  Vec3 measured=scale(a,-1); // quasi-static downward gravity estimate
  Vec3 predictedDown=rotate(conjugate(qNB),{0,0,1});
  Vec3 correction={0,0,0};
  double an=norm(a);
  bool accelUsed=isfinite(an) && an>1 && fabs(an-referenceAccelNorm)<0.5;
  if (accelUsed) correction=scale(crossV(scale(measured,1/an),predictedDown),K_ACCEL);
  bool magUsed=false;
  if (magCalibrated && readMagRaw(rawM)) {
    Vec3 m=calibratedMag(rawM); double mn=norm(m);
    if (mn>0.7*referenceFieldNorm && mn<1.3*referenceFieldNorm) {
      Vec3 predictedM=rotate(conjugate(qNB),fieldN);
      // Apply magnetic correction about vertical only, protecting tilt.
      double yawError=dot(crossV(scale(m,1/mn),predictedM),predictedDown);
      correction=plusV(correction,scale(predictedDown,K_MAG*yawError)); magUsed=true;
    }
  }
  Vec3 omega=plusV(g,correction);
  Quat dq=multiply(qNB,{0,omega.x,omega.y,omega.z});
  qNB=unit({qNB.w+0.5*dt*dq.w,qNB.x+0.5*dt*dq.x,
            qNB.y+0.5*dt*dq.y,qNB.z+0.5*dt*dq.z});
  if (++logDivider%2) return; // 50 Hz CSV
  Vec3 predicted=rotate(conjugate(qNB),{0,0,GRAVITY});
  Vec3 residual=sub(predicted,measured),gN=rotate(qNB,measured);
  EulerZYX e=toEuler(qNB);
  bool quasiStatic=accelUsed && norm(g)<5*PI_D/180;
  // Compact precision keeps 50 Hz CSV within 115200-baud UART throughput.
  Serial.printf("%lu,%.5f,%.5f,%.5f,%.5f,",(unsigned long)now,qNB.w,qNB.x,qNB.y,qNB.z);
  Serial.printf("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,",predicted.x,predicted.y,predicted.z,measured.x,measured.y,measured.z);
  Serial.printf("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,",residual.x,residual.y,residual.z,norm(residual),gN.x,gN.y,gN.z);
  Serial.printf("%.2f,%.2f,%.2f,%.5f,%.1f,%u,%u,%u,%u\n",e.roll*180/PI_D,e.pitch*180/PI_D,e.yaw*180/PI_D,
    norm(sub(predicted,gravityEuler(e))),eulerRateGain(e),fabs(cos(e.pitch))<0.05?1u:0u,
    accelUsed?1u:0u,magUsed?1u:0u,quasiStatic?1u:0u);
}
