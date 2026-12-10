// Balance controller: sensor fusion (IMU + wheel encoders) and the cascaded PID loops.
// Portable C++ (no Arduino): the same file runs on the ESP32 and in the native simulator test/sim.
//
//   gyro ──┐                      ┌─► tilt angle θ, rate ω (Kalman, accelerometer gated + encoder-corrected)
//   accel ─┴─► PitchKalman ───────┤
//   encoders ─► wheel speeds ψ̇ ───┴─► ground speed v = r (ψ̇ + ω)   (the IMU cannot measure this)
//
//   speed PI  (vRef - v) ─────────► θ_ref        (outer loop; its integral = position hold)
//   angle PD  (θ_ref - θ, ω) ─────► u_bal        (inner loop; D from the gyro, no derivative kick)
//   yaw  PI   (gyro z + heading hold from encoders) ─► u_turn
//   u_left  = u_bal - u_turn + kBemf*ψ̇_left      (back-EMF feed-forward makes torque ∝ command)
//   u_right = u_bal + u_turn + kBemf*ψ̇_right
//
// Sign conventions: θ > 0 = leaning FORWARD; wheel counts > 0 = rolling forward; yaw > 0 = turning LEFT.
#pragma once
#include "filters.h"
#include "pid.h"

namespace sbr {

struct Params {
  // ---- robot geometry (measure yours) ----
  float wheelRadius = 0.0325f;           // m
  float track = 0.167f;                   // m, between the wheel contact centres
  float countsPerRev = 11.f * 4.f * 34.f;// wheel-shaft counts: 11 pulses x4 (quadrature) x gear ratio

  // ---- estimator ----
  float qAngle = 2e-5f, qBias = 1e-7f, rAcc = 3e-3f;
  float gyroLpHz = 40.f;                 // low-pass for the D term
  float speedLpHz = 8.f;                 // low-pass for the fused ground speed
  float accelLpHz = 3.f;                 // low-pass for the cart acceleration used to correct the accelerometer
  float accCompGain = 1.f;               // 0 = off, 1 = remove the cart acceleration from the accelerometer angle
  float trimAngle = 0.f;                 // rad, mechanical balance point offset

  // ---- angle loop (inner) ----
  float kp = 0.f, ki = 0.f, kd = 0.f;    // [1/rad], [1/(rad s)], [s/rad]  (output = fraction of battery voltage)
  // ---- speed loop (outer) ----
  float kvp = 0.f, kvi = 0.f;            // [rad per m/s], [rad per m]
  float thetaRefMax = 10.f * DEG;        // largest lean the speed loop may ask for
  float thetaRefSlew = 60.f * DEG;       // rad/s
  float vRefSlew = 0.8f;                 // m/s^2, joystick speed command is ramped (smooth starts and stops)
  // ---- yaw ----
  float kyp = 0.f, kyi = 0.f;            // [1/(rad/s)]
  float kHead = 3.f;                     // rad/s of yaw rate per rad of heading error (heading hold)
  float yawMax = 0.25f;                  // largest yaw correction (fraction of battery): a bad heading must never spin the robot hard
  // ---- motor ----
  float kBemf = 0.f;                     // fraction per (rad/s) wheel speed = 1 / (no-load wheel speed at full PWM)
  float uLpHz = 0.f;                     // optional low-pass on the final command (0 = off)
  float deadZone = 0.22f;                // PWM duty at which the wheel starts to turn (used by the motor map, set live)
  // ---- safety / start ----
  float tiltCutDeg = 35.f;
  float armDeg = 3.f;                    // must be within +-armDeg to arm
  float armHold = 0.5f;                  // s upright before arming
  float rampTime = 0.5f;                 // s soft start
};

enum class State : uint8_t { DISARMED, WAIT_UPRIGHT, RUNNING };

struct Input {
  float gyroPitch;     // rad/s, > 0 forward lean (raw, static offset already removed)
  float gyroYaw;       // rad/s, > 0 turning left
  float ax, az, aNorm; // accelerometer in g: ax = -sin(pitch) at rest, az = cos(pitch), aNorm = |a|
  int32_t encL, encR;  // counts, > 0 forward
};

struct Output {
  float uL = 0.f, uR = 0.f;   // commands, -1..1 (fraction of battery voltage)
};

struct Debug {
  float theta, omega, v, thetaRef, uBal, uYaw, bias, heading, pos;
};

class BalanceController {
 public:
  Params p;
  PitchKalman kf;

  void configure(float dt) {   // call after changing p (also while running)
    dt_ = dt;
    kf.qAngle = p.qAngle; kf.qBias = p.qBias; kf.rAcc = p.rAcc;
    lpOmega_.setCutoff(p.gyroLpHz, dt);
    lpV_.setCutoff(p.speedLpHz, dt);
    lpA_.setCutoff(p.accelLpHz, dt);
    lpWL_.setCutoff(25.f, dt); lpWR_.setCutoff(25.f, dt);
    lpU_.setCutoff(p.uLpHz, dt);
    pidAngle_.kp = p.kp; pidAngle_.ki = p.ki; pidAngle_.kd = p.kd;
    pidAngle_.outMin = -1.f; pidAngle_.outMax = 1.f; pidAngle_.iMin = -0.2f; pidAngle_.iMax = 0.2f;
    pidSpeed_.kp = p.kvp; pidSpeed_.ki = p.kvi; pidSpeed_.kd = 0.f;
    pidSpeed_.outMin = -p.thetaRefMax; pidSpeed_.outMax = p.thetaRefMax;
    pidSpeed_.iMin = -p.thetaRefMax; pidSpeed_.iMax = p.thetaRefMax;
    pidYaw_.kp = p.kyp; pidYaw_.ki = p.kyi; pidYaw_.kd = 0.f;
    pidYaw_.outMin = -p.yawMax; pidYaw_.outMax = p.yawMax; pidYaw_.iMin = -p.yawMax; pidYaw_.iMax = p.yawMax;
  }

  void setCommand(float vRef, float yawRateRef) { vRef_ = vRef; yawRef_ = yawRateRef; }
  void requestArm(bool on) { armReq_ = on; if (!on) state_ = State::DISARMED; }
  State state() const { return state_; }
  const Debug& debug() const { return dbg_; }
  float tilt() const { return theta_; }

  Output step(const Input& in) {
    const float dt = dt_;
    // ---------------- 1. tilt estimate -----------------------------------------------------
    float accAngle = std::atan2(-in.ax + p.accCompGain * aCartG_, in.az);
    theta_ = kf.update(in.gyroPitch, accAngle, in.aNorm, dt) - p.trimAngle;
    float omega = in.gyroPitch - kf.bias;
    float omegaD = lpOmega_.update(omega);

    // ---------------- 2. wheels: encoder -> relative speed -> fused ground speed ------------
    const float rad = 2.f * PI_F / p.countsPerRev;
    float psiL = in.encL * rad, psiR = in.encR * rad;
    if (!encPrimed_) { psiLp_ = psiL; psiRp_ = psiR; encPrimed_ = true; }
    float wL = (psiL - psiLp_) / dt, wR = (psiR - psiRp_) / dt;     // wheel speed relative to the body
    psiLp_ = psiL; psiRp_ = psiR;
    float wLf = lpWL_.update(wL), wRf = lpWR_.update(wR);
    float vRaw = p.wheelRadius * (0.5f * (wL + wR) + omega);        // ground speed = r (relative + body pitch rate)
    float vPrev = v_;
    v_ = lpV_.update(vRaw);
    aCartG_ = lpA_.update((v_ - vPrev) / dt) / G;
    heading_ = p.wheelRadius * (psiR - psiL) / p.track;
    pos_ = p.wheelRadius * (0.5f * (psiL + psiR) + (theta_ + p.trimAngle));

    // ---------------- 3. state machine ------------------------------------------------------
    float tiltDeg = theta_ / DEG;
    if (state_ != State::DISARMED && std::fabs(tiltDeg) > p.tiltCutDeg) { state_ = State::DISARMED; armReq_ = false; }
    if (armReq_ && state_ == State::DISARMED) { state_ = State::WAIT_UPRIGHT; upright_ = 0.f; }
    if (state_ == State::WAIT_UPRIGHT) {
      if (std::fabs(tiltDeg) < p.armDeg) upright_ += dt; else upright_ = 0.f;
      if (upright_ >= p.armHold) {
        state_ = State::RUNNING; ramp_ = 0.f;
        pidAngle_.reset(); pidSpeed_.reset(); pidYaw_.reset();
        thetaRef_.reset(0.f); vSlew_.reset(0.f); headingTarget_ = heading_; lpU_.reset(0.f);
        runT_ = 0.f; satT_ = 0.f;
      }
    }
    Output out;
    if (state_ != State::RUNNING) {
      dbg_ = {theta_, omega, v_, 0.f, 0.f, 0.f, kf.bias, heading_, pos_};
      return out;
    }
    ramp_ = clampv(ramp_ + dt / std::max(p.rampTime, 1e-3f), 0.f, 1.f);

    // ---------------- 4. outer loop: speed PI -> lean angle ---------------------------------
    float vRef = vSlew_.update(vRef_, p.vRefSlew, dt);
    // Windup guard: while the wheels cannot lean the body (robot held, wheels in the air or slipping) the speed
    // loop is positive feedback and would pin the lean request at its limit. So the speed loop is frozen (and its
    // integrator cleared) during the first second after start and whenever the motors sit at full output for
    // >0.25 s while the body is nearly upright.
    runT_ += dt;
    bool sat = std::fabs(lastUL_) >= 0.99f || std::fabs(lastUR_) >= 0.99f;
    if (sat && std::fabs(tiltDeg) < 8.f) satT_ += dt; else satT_ = 0.f;
    float thetaCmd = 0.f;
    if (runT_ < 1.0f || satT_ > 0.25f) pidSpeed_.reset();
    else thetaCmd = pidSpeed_.update(vRef - v_, dt);
    float thetaRef = thetaRef_.update(thetaCmd, p.thetaRefSlew, dt);

    // ---------------- 5. inner loop: angle PD, D from the gyro ------------------------------
    // Leaning forward (theta > thetaRef) -> drive the wheels forward, so the error is (theta - thetaRef);
    // the PID subtracts kd*rate, hence the rate is passed with a minus sign (= +kd*omega).
    float uBal = pidAngle_.update(theta_ - thetaRef, dt, -omegaD);

    // ---------------- 6. yaw: rate PI, heading hold from the encoders -----------------------
    float yawRate = yawRef_;
    if (std::fabs(yawRef_) > 0.02f) headingTarget_ = heading_;
    else yawRate = clampv(p.kHead * (headingTarget_ - heading_), -1.5f, 1.5f);
    float uYaw = pidYaw_.update(yawRate - in.gyroYaw, dt);

    // ---------------- 7. mix + back-EMF feed-forward + soft start ---------------------------
    float base = lpU_.update(uBal);
    out.uL = ramp_ * clampv(base - uYaw + p.kBemf * wLf, -1.f, 1.f);
    out.uR = ramp_ * clampv(base + uYaw + p.kBemf * wRf, -1.f, 1.f);
    lastUL_ = out.uL; lastUR_ = out.uR;
    dbg_ = {theta_, omega, v_, thetaRef, uBal, uYaw, kf.bias, heading_, pos_};
    return out;
  }

 private:
  float dt_ = 0.005f;
  State state_ = State::DISARMED;
  bool armReq_ = false, encPrimed_ = false;
  float upright_ = 0.f, ramp_ = 0.f, runT_ = 0.f, satT_ = 0.f, lastUL_ = 0.f, lastUR_ = 0.f;
  float theta_ = 0.f, v_ = 0.f, aCartG_ = 0.f, heading_ = 0.f, headingTarget_ = 0.f, pos_ = 0.f;
  float psiLp_ = 0.f, psiRp_ = 0.f;
  float vRef_ = 0.f, yawRef_ = 0.f;
  LowPass lpOmega_, lpV_, lpA_, lpWL_, lpWR_, lpU_;
  SlewLimiter thetaRef_, vSlew_;
  PID pidAngle_, pidSpeed_, pidYaw_;
  Debug dbg_{};
};

}  // namespace sbr
