// Maps a controller command u in [-1, 1] to a PWM duty in [-1, 1] (portable).
// A geared DC motor does not move below some duty (static friction + driver drop = the "deadzone").
// Adding the deadzone as a fixed offset makes tiny commands jerk, so the offset is faded in
// smoothly over the first `eps` of the command: u=0 -> 0, u=eps -> dead + eps*(1-dead), then linear.
#pragma once
#include "filters.h"

namespace sbr {

inline float dutyFromCommand(float u, float dead, float eps = 0.04f) {
  float a = std::fabs(u);
  if (a < 1e-5f) return 0.f;
  if (a > 1.f) a = 1.f;
  float fade = a < eps ? a / eps : 1.f;
  float d = dead * fade + a * (1.f - dead);
  return u < 0.f ? -d : d;
}

}  // namespace sbr
