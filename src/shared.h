// Data shared between the control task (core 1, 200 Hz) and the network loop (core 0).
// Single 32-bit values are written atomically on the ESP32; the parameter block is copied under a lock.
#pragma once
#include <Arduino.h>
#include "control/tuned.h"

struct Shared {
  // ---- commands (web / serial -> control) ----
  volatile float vCmd = 0.f;          // m/s from the joystick
  volatile float yawCmd = 0.f;        // rad/s from the joystick (+ = left)
  volatile uint32_t lastCmdMs = 0;    // time of the last joystick message (failsafe)
  volatile bool armReq = false;
  volatile bool stopReq = false;
  // ---- telemetry (control -> web / serial) ----
  volatile float tiltDeg = 0.f, speed = 0.f, u = 0.f, vbat = 11.1f, thetaRefDeg = 0.f;
  volatile float uL = 0.f, uR = 0.f;          // per-wheel commands (before the dead-zone map), for logging
  volatile int32_t encL = 0, encR = 0;        // raw encoder counts, for logging
  volatile float testL = 0.f, testR = 0.f;    // raw wheel test drive (console 'm l r'), only while disarmed
  volatile uint32_t testUntilMs = 0;
  volatile uint8_t state = 0;
  volatile uint32_t overruns = 0, i2cErr = 0, encErr = 0, maxLoopUs = 0;
  // ---- live parameter update (web / serial -> control) ----
  sbr::Params pending;
  volatile bool paramsDirty = false;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
};
extern Shared gShared;
