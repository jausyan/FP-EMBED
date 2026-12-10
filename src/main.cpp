// Self-balancing robot, ITS Praktikum Sistem Tertanam final project.
//   ESP32-WROOM + MPU6050 + 2x JGA25-370 (12 V, encoder) + L298N.
//   Core 1 : 200 Hz control task  (IMU + encoders -> fusion -> cascaded PID -> PWM)
//   Core 0 : WiFi / web panel (remote control) , serial console for tuning
#include <Arduino.h>
#include "battery.h"
#include "config.h"
#include "control/balance.h"
#include "encoder.h"
#include "imu.h"
#include "motor.h"
#include "settings.h"
#include <BluetoothSerial.h>
#include "shared.h"
#include "web_panel.h"

Shared gShared;
static Imu imu;
static Battery battery;
static sbr::BalanceController ctl;
static bool plotOn = false;
static BluetoothSerial SerialBT;

static void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  int i2cFail = 0;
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
    if (gShared.armReq) { ctl.requestArm(true); gShared.armReq = false; }

    ImuSample s;
    static uint32_t imuRec = 0;
    if (imu.recoveries() != imuRec) { imuRec = imu.recoveries(); ctl.kf.primed = false; ctl.requestArm(false); gShared.i2cErr = imu.errors(); }   // restarted chip: re-read the tilt, ask for ARM again
    if (!imu.read(s)) {                              // I2C problem: never keep driving blind
      if (++i2cFail > 4) { ctl.requestArm(false); motorsStop(); }
      gShared.i2cErr = imu.errors();
      continue;
    }
    i2cFail = 0;

    // ---- commands: RC joystick (failsafe: no message for 300 ms = stand still) ----
    float v = 0.f, yaw = 0.f;
    if (millis() - gShared.lastCmdMs < 300) { v = gShared.vCmd; yaw = gShared.yawCmd; }
    ctl.setCommand(v, yaw);

    sbr::Input in;
    in.gyroPitch = s.gyroPitch; in.gyroYaw = s.gyroYaw;
    in.ax = s.ax; in.az = s.az; in.aNorm = s.aNorm;
    in.encL = encoderLeft(); in.encR = encoderRight();
    sbr::Output out = ctl.step(in);

    if (ctl.state() == sbr::State::RUNNING) {
      float c = battery.compensation();
      motorsDrive(out.uL * c, out.uR * c, ctl.p.deadZone);
    } else if (millis() < gShared.testUntilMs) {
      motorsDriveRaw(gShared.testL, gShared.testR);   // wheel test from the console, never while balancing
    } else {
      motorsStop();
    }

    const sbr::Debug& d = ctl.debug();
    gShared.tiltDeg = d.theta / sbr::DEG;
    gShared.speed = d.v;
    gShared.u = 0.5f * (out.uL + out.uR);
    gShared.uL = out.uL; gShared.uR = out.uR; gShared.encL = in.encL; gShared.encR = in.encR;
    gShared.thetaRefDeg = d.thetaRef / sbr::DEG;
    gShared.state = (uint8_t)ctl.state();
    gShared.encErr = encoderErrors();
    uint32_t dt = micros() - t0;
    if (dt > gShared.maxLoopUs) gShared.maxLoopUs = dt;
    if (dt > 4000) gShared.overruns++;
  }
}

// One console, two inputs: the USB serial port and Bluetooth serial ("SBR-Robot"). Replies go to the port that asked.
static void handleLine(char* line, Print& out) {
  if (!strcmp(line, "arm")) gShared.armReq = true;
  else if (!strcmp(line, "stop")) { gShared.stopReq = true; gShared.testUntilMs = 0; }
  else if (!strcmp(line, "save")) { portENTER_CRITICAL(&gShared.mux); sbr::Params p = gShared.pending; portEXIT_CRITICAL(&gShared.mux); saveParams(p); out.println("saved"); }
  else if (!strcmp(line, "reset")) { clearSavedParams(); out.println("flash cleared, reboot to use the defaults of tuned.h"); }
  else if (line[0] == 'm' && line[1] == ' ') {          // m <left duty> <right duty>: spin the wheels for 8 s (wheels in the air!)
    float l = 0, r = 0;
    if (sscanf(line + 2, "%f %f", &l, &r) == 2) {
      gShared.testL = constrain(l, -0.6f, 0.6f); gShared.testR = constrain(r, -0.6f, 0.6f);
      gShared.testUntilMs = millis() + 8000;
      out.printf("wheel test L=%.2f R=%.2f for 8 s\n", gShared.testL, gShared.testR);
    }
  }
  else if (!strcmp(line, "plot")) { plotOn = !plotOn; out.println(plotOn ? "plot on" : "plot off"); }
  else if (!strcmp(line, "get")) {
    for (int i = 0; i < NPARAMS; i++) out.printf("%s=%.5f\n", PARAMS[i].name, gShared.pending.*(PARAMS[i].field));
    out.printf("loop max %u us, overruns %u, i2c errors %u, encoder errors %u, vbat %.2f (lowest since arm %.2f)\n",
               (unsigned)gShared.maxLoopUs, (unsigned)gShared.overruns, (unsigned)gShared.i2cErr,
               (unsigned)gShared.encErr, gShared.vbat, battery.rawMin());
  } else {
    char* eq = strchr(line, '=');
    if (eq) {
      *eq = 0;
      portENTER_CRITICAL(&gShared.mux);
      bool ok = setParam(gShared.pending, line, atof(eq + 1));
      if (ok) gShared.paramsDirty = true;
      portEXIT_CRITICAL(&gShared.mux);
      out.println(ok ? "ok" : "unknown parameter (type get)");
    }
  }
}

static void pollConsole(Stream& in, Print& out, char* line, int& n, int cap) {
  while (in.available()) {
    char ch = in.read();
    if (ch != '\n' && ch != '\r') { if (n < cap - 1) line[n++] = ch; continue; }
    line[n] = 0; n = 0;
    if (line[0]) handleLine(line, out);
  }
}

static void serialConsole() {
  static char usbLine[48], btLine[48];
  static int usbN = 0, btN = 0;
  pollConsole(Serial, Serial, usbLine, usbN, sizeof(usbLine));
  pollConsole(SerialBT, SerialBT, btLine, btN, sizeof(btLine));
}

void setup() {
  Serial.begin(115200);
  motorsBegin();                                   // outputs LOW first
  pinMode(PIN_LED, OUTPUT);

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
  base.deadZone = MOTOR_DEADZONE;
  loadParams(base);                                // values saved from the panel override tuned.h
  gShared.pending = base;
  ctl.p = base;
  ctl.configure(CONTROL_DT);

  SerialBT.begin("SBR-Robot");                     // wireless console (pair once, then /dev/rfcomm0 or a serial app)
  webPanelBegin();
  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  Serial.println("Ready. Hold the robot upright, press ARM in the panel (or type 'arm'). Commands: get, kp=.., save, plot, stop");
}

void loop() {
  webPanelLoop();
  serialConsole();
  static uint32_t tBat = 0, tPlot = 0;
  uint32_t now = millis();
  if (now - tBat >= 50) { tBat = now; battery.update(); gShared.vbat = battery.volts();
    // Protect the LiPo without locking the robot out: at rest (motors off) ARM needs VBAT_ARM_MIN; while balancing the pack
    // sags under motor current, so only a LONG low reading (VBAT_CUTOFF for VBAT_CUTOFF_MS) disarms.
    static uint32_t lowSince = 0; static bool wasRun = false, warned = false;
    bool run = gShared.state == 2;
    if (run && !wasRun) battery.resetMin();
    wasRun = run;
    float thr = run ? VBAT_CUTOFF : VBAT_ARM_MIN;
    if (PIN_VBAT >= 0 && battery.volts() < thr) {
      if (!lowSince) lowSince = now;
      if (now - lowSince > (run ? VBAT_CUTOFF_MS : 500)) {
        gShared.stopReq = true;
        if (!warned) { warned = true; Serial.printf("LOW BATTERY %.2f V (limit %.1f V): %s\n", battery.volts(), thr, run ? "disarmed" : "ARM refused - charge the pack"); }
      }
    } else { lowSince = 0; warned = false; } }
  
  if (plotOn && now - tPlot >= 20) {               // Arduino Serial Plotter / VS Code: tilt, lean command, speed*10, motor*10
    tPlot = now;
    char pl[160];
    int len = snprintf(pl, sizeof(pl), "tilt:%.2f,lean_cmd:%.2f,speed_x10:%.2f,motor_x10:%.2f,ul:%.2f,ur:%.2f,el:%ld,er:%ld,st:%u\n",
                       gShared.tiltDeg, gShared.thetaRefDeg, gShared.speed * 10.f, gShared.u * 10.f, gShared.uL * 10.f,
                       gShared.uR * 10.f, (long)gShared.encL, (long)gShared.encR, (unsigned)gShared.state);
    Serial.write((const uint8_t*)pl, len);
    if (SerialBT.hasClient()) SerialBT.write((const uint8_t*)pl, len);
  }
  digitalWrite(PIN_LED, gShared.state == 2 ? HIGH : ((now / (gShared.state == 1 ? 150 : 700)) & 1));
  delay(2);
}
