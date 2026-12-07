// Controller defaults for the L298 driver (about 1.8 V drop, dead zone about 30 %). These numbers were found with test/sim (see test/sim/tune.py) for the nominal robot.
// The real robot will differ: use the live tuning panel / serial commands, then copy the final values here.
#pragma once
#include "balance.h"

namespace sbr {

inline Params tunedParams() {
  Params p;
  p.kp = 9.25f;  p.ki = 0.f;   p.kd = 0.22f;     // angle loop  (output per rad, per rad/s)
  p.kvp = 0.34f; p.kvi = 0.084f;                  // speed loop  (rad lean per m/s, per m)
  p.kyp = 0.25f; p.kyi = 0.63f;                  // yaw loop
  p.kBemf = 0.097f;                              // back-EMF feed-forward (about 1 / no-load wheel speed in rad/s)
  return p;
}

}  // namespace sbr
