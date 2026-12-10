// Controller defaults = BASE PID tuned on the real robot (3S, 2026-12-10): kp/kd/gyroLp/dead from recorded runs, speed/yaw loops from the sim.
// Reference screenshot: img/tune-1.jpeg
#pragma once
#include "balance.h"

namespace sbr {

inline Params tunedParams() {
  Params p;
  p.kp = 4.0f;     p.ki = 0.0f;   p.kd = 0.135f;       // angle loop
  p.kvp = 0.5108f; p.kvi = 0.0553f;                  // speed loop
  p.kyp = 0.0918f; p.kyi = 1.947f;                  // yaw loop
  p.kHead = 3.0f;
  p.kBemf = 0.045f;                              // back-EMF feed-forward
  p.trimAngle = 0.0f;                      // rad
  p.gyroLpHz = 100.0f; p.speedLpHz = 8.0f; p.uLpHz = 0.0f;
  p.vRefSlew = 0.8f; p.thetaRefMax = 0.17453f;
  return p;
}

}  // namespace sbr
