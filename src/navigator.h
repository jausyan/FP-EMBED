// Mode 2: line following with a 5-channel digital IR array (portable: no Arduino calls).
// The navigator only produces the two commands the balance controller already understands:
//   vRef (m/s) and yawRef (rad/s, + = left). The robot keeps balancing by itself.
#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>

namespace sbr {

struct NavParams {
  float vMax = 0.25f;        // m/s on a straight
  float vMin = 0.10f;        // m/s in the sharpest curve
  float kp = 0.9f;           // rad/s of yaw rate per unit of line position (-2..+2)
  float kd = 0.05f;
  float yawMax = 1.8f;
  float lostHold = 0.4f;     // s: keep turning towards the last known side
  float lostStop = 1.0f;     // s: after this the robot stops and just stands
};

struct NavOut {
  float vRef = 0.f, yawRef = 0.f;
  bool lost = false;
  float position = 0.f;
};

class Navigator {
 public:
  NavParams p;
  // bits: bit i = 1 when sensor i (0 = leftmost) sees the black line
  NavOut update(uint8_t bits, float dt) {
    static const float W[5] = {+2.f, +1.f, 0.f, -1.f, -2.f};    // line on the LEFT -> positive -> turn left
    int n = 0;
    float sum = 0.f;
    for (int i = 0; i < 5; i++)
      if (bits & (1u << i)) { sum += W[i]; n++; }
    NavOut o;
    if (n == 0) {                                   // line lost (or a gap / red checkpoint dot)
      lostT_ += dt;
      o.lost = true;
      if (lostT_ < p.lostHold) {
        o.vRef = p.vMin;
        o.yawRef = (lastPos_ >= 0 ? 1.f : -1.f) * std::min(p.yawMax, std::fabs(lastPos_) * p.kp + 0.5f);
      } else if (lostT_ < p.lostStop) {
        o.vRef = p.vMin * 0.5f; o.yawRef = 0.f;
      }
      o.position = lastPos_;
      return o;
    }
    lostT_ = 0.f;
    float pos = (n == 5) ? 0.f : sum / n;           // all 5 on = crossing / wide mark: go straight
    float d = (pos - lastPos_) / dt;
    dF_ += 0.3f * (d - dF_);
    lastPos_ = pos;
    o.position = pos;
    o.yawRef = std::max(-p.yawMax, std::min(p.yawMax, p.kp * pos + p.kd * dF_));
    float k = std::min(1.f, std::fabs(pos) / 2.f);
    o.vRef = p.vMax - (p.vMax - p.vMin) * k;
    return o;
  }
  void reset() { lastPos_ = 0.f; dF_ = 0.f; lostT_ = 0.f; }
 private:
  float lastPos_ = 0.f, dF_ = 0.f, lostT_ = 0.f;
};

}  // namespace sbr
