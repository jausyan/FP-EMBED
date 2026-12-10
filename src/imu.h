// MPU6050 (GY-521) driver, register level (no library). Output is already in ROBOT axes (see config.h):
// pitch rate > 0 = leaning forward, yaw rate > 0 = turning left, ax = -sin(pitch) at rest.
#pragma once
#include <Arduino.h>

struct ImuSample {
  float gyroPitch;   // rad/s, offset removed
  float gyroYaw;     // rad/s, offset removed
  float ax, ay, az;  // g (robot axes: x forward, y left, z up)
  float aNorm;       // |a| in g, all three axes
  float pitchAcc;    // rad, from the accelerometer only (for plots)
};

class Imu {
 public:
  bool begin();                        // I2C + registers, returns false if the chip does not answer
  bool calibrate(uint16_t ms = 2000);  // average the gyro while the robot is still
  bool read(ImuSample& s);             // false on an I2C error
  float offPitch() const { return off_[0]; }
  uint32_t errors() const { return errors_; }
  uint32_t recoveries() const { return recoveries_; }   // bus/chip restarts after a hang or a power glitch
 private:
  bool configure();                    // wake + filter + ranges (also used after a chip reset)
  void recover();                      // clear a stuck I2C bus, restart the bus and the chip
  bool readRaw(int16_t raw[7]);
  float accScale_ = 1.0f;              // accelerometer gain correction: |a| must be exactly 1 g while still
  float off_[3] = {0, 0, 0};           // gyro offsets, robot axes (rad/s): [pitch, yaw, roll]
  uint32_t errors_ = 0, recoveries_ = 0, failRun_ = 0, sameRun_ = 0, lastRecoverMs_ = 0;
  int16_t last_[7] = {0};
};
