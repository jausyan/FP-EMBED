// IMU test: gyro offset, accelerometer angle, Kalman angle.  Open the Serial Plotter at 115200.
// 1. Keep the robot still on the table during start-up (2 s calibration).
// 2. Lean the robot FORWARD: "kalman" must become POSITIVE. If not, fix IMU_*_AXIS / SIGN in config.h.
// 3. Shake it: compare "acc_angle" (noisy) with "kalman" (smooth) and see "acc_norm" move away from 1 g.
#include <Arduino.h>
#include "config.h"
#include "imu.h"
#include "control/filters.h"

static Imu imu;
static sbr::PitchKalman kf;

void setup() {
  Serial.begin(115200);
  if (!imu.begin()) { Serial.println("MPU6050 not found (SDA=21, SCL=22, 3V3, GND)"); for (;;) delay(1000); }
  Serial.println("keep still: calibrating gyro ...");
  while (!imu.calibrate(2000)) Serial.println("moved, again ...");
  Serial.printf("gyro offset pitch = %.4f rad/s (%.2f deg/s)\n", imu.offPitch(), imu.offPitch() / sbr::DEG);
}

void loop() {
  static uint32_t next = micros();
  static float gyroAngle = 0;
  next += 5000;
  while ((int32_t)(micros() - next) < 0) {}
  ImuSample s;
  if (!imu.read(s)) { Serial.println("I2C error"); return; }
  float k = kf.update(s.gyroPitch, s.pitchAcc, s.aNorm, 0.005f);
  gyroAngle += s.gyroPitch * 0.005f;           // pure integration: drifts away on purpose
  static int n = 0;
  if (++n % 4 == 0)
    Serial.printf("acc_angle:%.2f,gyro_integral:%.2f,kalman:%.2f,gyro_bias_dps:%.3f,acc_norm_x10:%.2f,ax:%.2f,ay:%.2f,az:%.2f\n",
                  s.pitchAcc / sbr::DEG, gyroAngle / sbr::DEG, k / sbr::DEG, kf.bias / sbr::DEG, s.aNorm * 10.f, s.ax, s.ay, s.az);
}
