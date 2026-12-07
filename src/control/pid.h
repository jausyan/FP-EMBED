// PID with the properties a balancing robot needs (portable, no Arduino dependency).
//   * derivative on the MEASUREMENT (pass the measured rate, e.g. the gyro) -> no kick on set-point changes
//   * the integrator stores ki*error, so gains can be changed while running without a jump
//   * conditional anti-windup: no integration while the output is saturated in the error direction
#pragma once
#include "filters.h"

namespace sbr {

struct PID {
  float kp = 0.f, ki = 0.f, kd = 0.f;
  float outMin = -1.f, outMax = 1.f;
  float iMin = -1.f, iMax = 1.f;       // clamp of the integrator contribution
  float i = 0.f;                       // integrator contribution (already multiplied by ki)

  // err = setpoint - measurement ; rate = d(measurement)/dt (0 if D is unused)
  float update(float err, float dt, float rate = 0.f) {
    float un = kp * err + i - kd * rate;
    float u = clampv(un, outMin, outMax);
    bool pushing = (un > outMax && err > 0.f) || (un < outMin && err < 0.f);
    if (!pushing) i += ki * err * dt;
    i = clampv(i, iMin, iMax);
    return u;
  }
  void reset() { i = 0.f; }
};

}  // namespace sbr
