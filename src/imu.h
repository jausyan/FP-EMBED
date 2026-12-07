// MPU6050 (GY-521) driver, register level (no library). Output is already in ROBOT axes (see config.h):
// pitch rate > 0 = leaning forward, yaw rate > 0 = turning left, ax = -sin(pitch) at rest.
#pragma once
#include <Arduino.h>

struct ImuSample {
  float gyroPitch;   // rad/s, offset removed
  float gyroYaw;     // rad/s, offset removed
  float ax, az;      // g (robot axes)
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
 private:
  bool readRaw(int16_t raw[7]);
  float off_[3] = {0, 0, 0};           // gyro offsets, robot axes (rad/s): [pitch, yaw, roll]
  uint32_t errors_ = 0;
};
