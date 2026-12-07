// Self-balancing robot, ITS Praktikum Sistem Tertanam final project.
//   ESP32-WROOM + MPU6050 + 2x JGA25-370 (12 V, encoder) + L9110S.
//   Core 1 : 200 Hz control task  (IMU + encoders -> fusion -> cascaded PID -> PWM)
//   Core 0 : WiFi / web panel (mode 1: RC) , serial console for tuning
//   Mode 2 : the IR line array drives the same speed / turn commands (navigator.h).
#include <Arduino.h>
#include "battery.h"
#include "config.h"
#include "control/balance.h"
#include "encoder.h"
#include "imu.h"
#include "motor.h"
#include "navigator.h"
#include "settings.h"
#include "shared.h"
#include "web_panel.h"

Shared gShared;
static Imu imu;
static Battery battery;
static sbr::BalanceController ctl;
static sbr::Navigator nav;
static bool plotOn = false;

static uint8_t readLineBits() {
  uint8_t b = 0;
  for (int i = 0; i < 5; i++)
    if ((digitalRead(PIN_IR[i]) == HIGH) == IR_ACTIVE_HIGH) b |= (1u << i);
  return b;
}

static void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  int i2cFail = 0;
  int lastMode = 0;
  for (;;) {
    vTaskDelayUntil(&last, period);
    uint32_t t0 = micros();

    if (gShared.paramsDirty) {                       // live tuning from the panel / serial
      portENTER_CRITICAL(&gShared.mux);
      sbr::Params p = gShared.pending;
      gShared.paramsDirty = false;
      portEXIT_CRITICAL(&gShared.mux);
      ctl.p = p;
      ctl.configure(CONTROL_DT);
    }
    if (gShared.stopReq) { ctl.requestArm(false); gShared.stopReq = false; gShared.armReq = false; }
    if (gShared.armReq) { ctl.requestArm(true); gShared.armReq = false; nav.reset(); }

    ImuSample s;
    if (!imu.read(s)) {                              // I2C problem: never keep driving blind
      if (++i2cFail > 4) { ctl.requestArm(false); motorsStop(); }
      gShared.i2cErr = imu.errors();
      continue;
    }
    i2cFail = 0;

    // ---- commands: RC joystick (with failsafe) or the line follower ----
    float v = 0.f, yaw = 0.f;
    int mode = gShared.mode;
    if (mode != lastMode) { nav.reset(); lastMode = mode; }
    if (mode == 0) {
      if (millis() - gShared.lastCmdMs < 300) { v = gShared.vCmd; yaw = gShared.yawCmd; }
    } else {
      sbr::NavOut o = nav.update(readLineBits(), CONTROL_DT);
      v = o.vRef; yaw = o.yawRef;
      gShared.linePos = o.position;
      gShared.lineLost = o.lost;
    }
    ctl.setCommand(v, yaw);

    sbr::Input in;
    in.gyroPitch = s.gyroPitch; in.gyroYaw = s.gyroYaw;
    in.ax = s.ax; in.az = s.az; in.aNorm = s.aNorm;
    in.encL = encoderLeft(); in.encR = encoderRight();
    sbr::Output out = ctl.step(in);

    if (ctl.state() == sbr::State::RUNNING) {
      float c = battery.compensation();
      motorsDrive(out.uL * c, out.uR * c);
    } else {
      motorsStop();
    }

    const sbr::Debug& d = ctl.debug();
    gShared.tiltDeg = d.theta / sbr::DEG;
    gShared.speed = d.v;
    gShared.u = 0.5f * (out.uL + out.uR);
    gShared.thetaRefDeg = d.thetaRef / sbr::DEG;
    gShared.state = (uint8_t)ctl.state();
    gShared.encErr = encoderErrors();
    uint32_t dt = micros() - t0;
    if (dt > gShared.maxLoopUs) gShared.maxLoopUs = dt;
    if (dt > 4000) gShared.overruns++;
  }
}

static void serialConsole() {
  static char line[48];
  static int n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') { if (n < (int)sizeof(line) - 1) line[n++] = ch; continue; }
    line[n] = 0; n = 0;
    if (!line[0]) continue;
    if (!strcmp(line, "arm")) gShared.armReq = true;
    else if (!strcmp(line, "stop")) gShared.stopReq = true;
    else if (!strcmp(line, "save")) { portENTER_CRITICAL(&gShared.mux); sbr::Params p = gShared.pending; portEXIT_CRITICAL(&gShared.mux); saveParams(p); Serial.println("saved"); }
    else if (!strcmp(line, "reset")) { clearSavedParams(); Serial.println("flash cleared, reboot to use the defaults of tuned.h"); }
    else if (!strcmp(line, "plot")) { plotOn = !plotOn; }
    else if (!strcmp(line, "rc")) gShared.mode = 0;
    else if (!strcmp(line, "auto")) gShared.mode = 1;
    else if (!strcmp(line, "get")) {
      for (int i = 0; i < NPARAMS; i++) Serial.printf("%s=%.5f\n", PARAMS[i].name, gShared.pending.*(PARAMS[i].field));
      Serial.printf("loop max %u us, overruns %u, i2c errors %u, encoder errors %u, vbat %.2f\n",
                    (unsigned)gShared.maxLoopUs, (unsigned)gShared.overruns, (unsigned)gShared.i2cErr,
                    (unsigned)gShared.encErr, gShared.vbat);
    } else {
      char* eq = strchr(line, '=');
      if (eq) {
        *eq = 0;
        portENTER_CRITICAL(&gShared.mux);
        bool ok = setParam(gShared.pending, line, atof(eq + 1));
        if (ok) gShared.paramsDirty = true;
        portEXIT_CRITICAL(&gShared.mux);
        Serial.println(ok ? "ok" : "unknown parameter (type get)");
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  motorsBegin();                                   // outputs LOW first
  pinMode(PIN_LED, OUTPUT);
  for (int i = 0; i < 5; i++) pinMode(PIN_IR[i], INPUT);

  if (!imu.begin()) {
    Serial.println("MPU6050 not found: check SDA/SCL/3V3/GND");
    for (;;) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(100); }
  }
  Serial.println("Keep the robot STILL on the floor: calibrating the gyro ...");
  while (!imu.calibrate(2000)) { Serial.println("moved, again ..."); digitalWrite(PIN_LED, !digitalRead(PIN_LED)); }
  encodersBegin();
  battery.begin();

  sbr::Params base = sbr::tunedParams();
  base.wheelRadius = WHEEL_RADIUS_M;
  base.track = TRACK_M;
  base.countsPerRev = COUNTS_PER_WHEEL_REV;
  loadParams(base);                                // values saved from the panel override tuned.h
  gShared.pending = base;
  ctl.p = base;
  ctl.configure(CONTROL_DT);

  webPanelBegin();
  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  Serial.println("Ready. Hold the robot upright, press ARM in the panel (or type 'arm'). Commands: get, kp=.., save, plot, stop");
}

void loop() {
  webPanelLoop();
  serialConsole();
  static uint32_t tBat = 0, tPlot = 0;
  uint32_t now = millis();
  if (now - tBat >= 50) { tBat = now; battery.update(); gShared.vbat = battery.volts(); }
  if (plotOn && now - tPlot >= 20) {               // Arduino Serial Plotter / VS Code: tilt, lean command, speed*10, motor*10
    tPlot = now;
    Serial.printf("tilt:%.2f,lean_cmd:%.2f,speed_x10:%.2f,motor_x10:%.2f\n", gShared.tiltDeg, gShared.thetaRefDeg,
                  gShared.speed * 10.f, gShared.u * 10.f);
  }
  digitalWrite(PIN_LED, gShared.state == 2 ? HIGH : ((now / (gShared.state == 1 ? 150 : 700)) & 1));
  delay(2);
}
