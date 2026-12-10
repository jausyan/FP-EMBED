// Optional battery voltage measurement (divider on PIN_VBAT). Without it the nominal voltage is assumed.
#pragma once
#include <Arduino.h>
#include "config.h"

class Battery {
 public:
  void begin() {
    if (PIN_VBAT >= 0) { analogReadResolution(12); analogSetPinAttenuation(PIN_VBAT, ADC_11db); }
    v_ = VBAT_NOMINAL;
  }
  void update() {            // call about 10-50 times per second
    if (PIN_VBAT < 0) return;
    float v = analogReadMilliVolts(PIN_VBAT) * 0.001f * VBAT_DIVIDER;
    if (v > 3.0f) { v_ += 0.05f * (v - v_); if (v < rawMin_) rawMin_ = v; }
  }
  float volts() const { return v_; }
  // multiply the controller command by this: keeps the torque the same while the battery sags.
  // Kept narrow on purpose: a sagging pack under heavy motor current would otherwise raise the loop gain (more current,
  // more sag, more gain) and make an oscillation worse.
  float compensation() const { return constrain(VBAT_NOMINAL / v_, 0.9f, 1.1f); }
  float rawMin() const { return rawMin_; }       // lowest instantaneous reading since resetMin(): shows the real sag spikes
  void resetMin() { rawMin_ = v_; }
  bool low() const { return PIN_VBAT >= 0 && v_ < VBAT_LOW; }
 private:
  float v_ = VBAT_NOMINAL, rawMin_ = 99.f;
};
