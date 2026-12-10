// Tunable parameters: one table used by the web panel, the serial console and the flash storage (NVS).
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "control/tuned.h"

struct ParamDef {
  const char* name;
  float sbr::Params::*field;
  float lo, hi;
};

// names are what you type on the serial console ("kp=9.5") and what the web sliders send
static const ParamDef PARAMS[] = {
    {"kp",    &sbr::Params::kp,    0.f,   60.f},      // angle loop
    {"kd",    &sbr::Params::kd,    0.f,   3.f},
    {"ki",    &sbr::Params::ki,    0.f,   20.f},
    {"kvp",   &sbr::Params::kvp,   0.f,   2.f},       // speed loop
    {"kvi",   &sbr::Params::kvi,   0.f,   2.f},
    {"kyp",   &sbr::Params::kyp,   0.f,   2.f},       // yaw loop
    {"kyi",   &sbr::Params::kyi,   0.f,   10.f},
    {"kHead", &sbr::Params::kHead, 0.f,   10.f},      // heading hold (same name as in sim/)
    {"kBemf", &sbr::Params::kBemf, 0.f,   0.4f},      // back-EMF feed-forward
    {"trim",  &sbr::Params::trimAngle, -0.2f, 0.2f},  // rad, mechanical balance point
    {"gyroLp", &sbr::Params::gyroLpHz, 0.f, 100.f},
    {"speedLp", &sbr::Params::speedLpHz, 1.f, 50.f},
    {"dead",  &sbr::Params::deadZone, 0.f, 0.5f},     // motor dead zone compensation (motor_test value)
    {"uLp",   &sbr::Params::uLpHz, 0.f,   100.f},     // optional output low-pass, 0 = off
    {"vSlew", &sbr::Params::vRefSlew, 0.1f, 5.f},
    {"tiltMax", &sbr::Params::thetaRefMax, 0.02f, 0.35f},
};
static const int NPARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

inline int findParam(const char* name) {
  for (int i = 0; i < NPARAMS; i++)
    if (strcmp(PARAMS[i].name, name) == 0) return i;
  return -1;
}

inline bool setParam(sbr::Params& p, const char* name, float v) {
  int i = findParam(name);
  if (i < 0 || !isfinite(v)) return false;
  p.*(PARAMS[i].field) = constrain(v, PARAMS[i].lo, PARAMS[i].hi);
  return true;
}

inline void loadParams(sbr::Params& p) {
  Preferences pr;
  if (!pr.begin("sbr", true)) return;
  for (int i = 0; i < NPARAMS; i++)
    if (pr.isKey(PARAMS[i].name)) p.*(PARAMS[i].field) = pr.getFloat(PARAMS[i].name);
  pr.end();
}

inline void saveParams(const sbr::Params& p) {
  Preferences pr;
  pr.begin("sbr", false);
  for (int i = 0; i < NPARAMS; i++) pr.putFloat(PARAMS[i].name, p.*(PARAMS[i].field));
  pr.end();
}

inline void clearSavedParams() {
  Preferences pr;
  pr.begin("sbr", false);
  pr.clear();
  pr.end();
}
