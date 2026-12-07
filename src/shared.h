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
  volatile int mode = 0;              // 0 = RC (mode 1), 1 = AUTO line following (mode 2)
  volatile bool armReq = false;
  volatile bool stopReq = false;
  // ---- telemetry (control -> web / serial) ----
  volatile float tiltDeg = 0.f, speed = 0.f, u = 0.f, vbat = 7.4f, linePos = 0.f, thetaRefDeg = 0.f;
  volatile uint8_t state = 0;
  volatile bool lineLost = false;
  volatile uint32_t overruns = 0, i2cErr = 0, encErr = 0, maxLoopUs = 0;
  // ---- live parameter update (web / serial -> control) ----
  sbr::Params pending;
  volatile bool paramsDirty = false;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
};
extern Shared gShared;
