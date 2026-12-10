#include "imu.h"
#include <Wire.h>
#include "config.h"

namespace {
constexpr uint8_t ADDR = 0x68;
constexpr float GYRO_LSB = 65.5f;          // +-500 deg/s
constexpr float ACC_LSB = 8192.0f;         // +-4 g
constexpr float DEG2RAD = 0.017453292519943295f;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
}  // namespace

bool Imu::begin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(5);
  Wire.beginTransmission(ADDR);
  if (Wire.endTransmission() != 0) return false;
  return configure();
}

bool Imu::configure() {
  bool ok = writeReg(0x6B, 0x80);          // reset
  delay(100);
  ok &= writeReg(0x6B, 0x01);              // wake, clock = gyro X PLL
  ok &= writeReg(0x19, 0x00);              // sample rate = 1 kHz (the loop reads the newest sample at 200 Hz)
  ok &= writeReg(0x1A, 0x03);              // digital low-pass: accel 44 Hz, gyro 42 Hz (first noise filter)
  ok &= writeReg(0x1B, 0x08);              // gyro +-500 deg/s
  ok &= writeReg(0x1C, 0x08);              // accel +-4 g
  return ok;
}

void Imu::recover() {
  // After a crash the chip can reset itself (it then sleeps and returns frozen data) or hold SDA low and hang the bus.
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {            // clock out whatever byte the chip is stuck in the middle of
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(6);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(6);
  }
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);     // STOP condition
  digitalWrite(PIN_SDA, LOW);  delayMicroseconds(6);
  digitalWrite(PIN_SCL, HIGH); delayMicroseconds(6);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(6);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(5);
  configure();
  recoveries_++;
  sameRun_ = 0;
}

bool Imu::readRaw(int16_t raw[7]) {
  Wire.beginTransmission(ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) { errors_++; return false; }
  if (Wire.requestFrom((int)ADDR, 14) != 14) { errors_++; return false; }
  for (int i = 0; i < 7; i++) {
    uint8_t h = Wire.read(), l = Wire.read();
    raw[i] = (int16_t)((h << 8) | l);
  }
  return true;
}

static inline void toRobot(const int16_t raw3[3], float scale, float out[3]) {
  // out = [forward, left, up]
  out[0] = IMU_FWD_SIGN * raw3[IMU_FWD_AXIS] * scale;
  out[1] = IMU_LEFT_SIGN * raw3[IMU_LEFT_AXIS] * scale;
  out[2] = IMU_UP_SIGN * raw3[IMU_UP_AXIS] * scale;
}

bool Imu::read(ImuSample& s) {
  int16_t r[7];
  bool ok = readRaw(r);
  if (ok) {                                // a sleeping / frozen chip returns identical bytes forever (noise never does)
    sameRun_ = (memcmp(r, last_, sizeof(last_)) == 0) ? sameRun_ + 1 : 0;
    memcpy(last_, r, sizeof(last_));
    if (sameRun_ >= 400) { errors_++; ok = false; }   // 2 s of byte-identical samples (a still robot never does that)
  }
  if (!ok) {
    if (++failRun_ >= 25 && millis() - lastRecoverMs_ > 300) { lastRecoverMs_ = millis(); recover(); failRun_ = 0; }
    return false;
  }
  failRun_ = 0;
  float a[3], g[3];
  toRobot(&r[0], accScale_ / ACC_LSB, a);                  // accel raw order: X Y Z
  int16_t gr[3] = {r[4], r[5], r[6]};
  toRobot(gr, DEG2RAD / GYRO_LSB, g);
  // right-hand rule in robot axes (x fwd, y left, z up): pitch (forward lean) = rotation about +y, yaw = about +z
  s.gyroPitch = g[1] - off_[0];
  s.gyroYaw = g[2] - off_[1];
  s.ax = a[0];
  s.ay = a[1];
  s.az = a[2];
  s.aNorm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  s.pitchAcc = atan2f(-a[0], a[2]);
  return true;
}

bool Imu::calibrate(uint16_t ms) {
  double sp = 0, sy = 0, sa = 0;
  int n = 0;
  uint32_t t0 = millis();
  float pmin = 1e9f, pmax = -1e9f;
  off_[0] = off_[1] = 0;
  while (millis() - t0 < ms) {
    int16_t r[7];
    if (readRaw(r)) {
      int16_t gr[3] = {r[4], r[5], r[6]};
      float g[3];
      toRobot(gr, DEG2RAD / GYRO_LSB, g);
      sp += g[1]; sy += g[2]; n++;
      float av[3];
      toRobot(&r[0], 1.0f / ACC_LSB, av);
      sa += sqrtf(av[0] * av[0] + av[1] * av[1] + av[2] * av[2]);
      pmin = min(pmin, g[1]); pmax = max(pmax, g[1]);
    }
    delay(2);
  }
  if (n < 50) return false;
  off_[0] = sp / n;
  off_[1] = sy / n;
  float an = sa / n;                       // still robot: |a| = 1 g. Some MPU6050 clones are several % off
  accScale_ = (an > 0.8f && an < 1.25f) ? 1.0f / an : 1.0f;
  return (pmax - pmin) < 0.35f;            // robot moved during calibration (> 20 deg/s spread) -> ask again
}
