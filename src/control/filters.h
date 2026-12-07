// Portable signal-processing blocks (no Arduino dependency, also compiled by test/sim).
#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>

namespace sbr {

constexpr float PI_F = 3.14159265358979f;
constexpr float DEG = PI_F / 180.0f;      // degrees -> radians
constexpr float G = 9.80665f;

template <class T> inline T clampv(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float sgn(float x) { return x > 0.f ? 1.f : (x < 0.f ? -1.f : 0.f); }

// 1st-order low-pass (exact discretisation of an RC filter). fc <= 0 -> pass-through.
struct LowPass {
  float a = 1.f, y = 0.f;
  bool primed = false;
  void setCutoff(float fc, float dt) {
    if (fc <= 0.f) { a = 1.f; return; }
    float rc = 1.f / (2.f * PI_F * fc);
    a = dt / (rc + dt);
  }
  float update(float x) {
    if (!primed) { y = x; primed = true; }
    y += a * (x - y);
    return y;
  }
  void reset(float v = 0.f) { y = v; primed = true; }
};

// Limits how fast a value may change (units per second).
struct SlewLimiter {
  float y = 0.f;
  float update(float x, float maxRate, float dt) {
    float d = maxRate * dt;
    y += clampv(x - y, -d, d);
    return y;
  }
  void reset(float v = 0.f) { y = v; }
};

// 2-state Kalman filter for the pitch angle: state = [angle, gyro bias].
//   predict : angle += (gyro - bias) * dt
//   update  : accelerometer angle, with a measurement noise that GROWS when |a| differs from 1 g
//             (vibration, jerks, collisions) so a bad accelerometer sample is ignored automatically.
// Units: radians, rad/s, seconds.
struct PitchKalman {
  float angle = 0.f, bias = 0.f;
  float P00 = 0.1f, P01 = 0.f, P10 = 0.f, P11 = 0.1f;
  float qAngle = 2e-5f;     // process noise of the angle   [rad^2/s]
  float qBias = 1e-7f;      // process noise of the bias    [rad^2/s^3]
  float rAcc = 3e-3f;       // accelerometer angle noise    [rad^2]
  float gateG = 0.05f;      // |a|-1g deviation at which R is multiplied by 2
  float rejectG = 0.5f;     // |a|-1g deviation above which the accelerometer is ignored
  bool primed = false;

  float update(float gyro, float accAngle, float accNorm, float dt) {
    if (!primed) { angle = accAngle; primed = true; }
    // --- predict
    angle += (gyro - bias) * dt;
    P00 += dt * (dt * P11 - P01 - P10 + qAngle);
    P01 -= dt * P11;
    P10 -= dt * P11;
    P11 += qBias * dt;
    // --- update
    float dev = std::fabs(accNorm - 1.f);
    if (dev < rejectG) {
      float x = dev / gateG;
      float R = rAcc * (1.f + x * x);
      float S = P00 + R;
      float K0 = P00 / S, K1 = P10 / S;
      float y = accAngle - angle;
      angle += K0 * y;
      bias += K1 * y;
      float p00 = P00, p01 = P01;
      P00 -= K0 * p00;
      P01 -= K0 * p01;
      P10 -= K1 * p00;
      P11 -= K1 * p01;
    }
    return angle;
  }
  void reset(float a = 0.f) { angle = a; primed = true; P00 = 0.1f; P01 = P10 = 0.f; P11 = 0.1f; }
};

}  // namespace sbr
