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
    if (v > 3.0f) v_ += 0.05f * (v - v_);
  }
  float volts() const { return v_; }
  // multiply the controller command by this: keeps the torque the same while the battery sags
  float compensation() const { return constrain(VBAT_NOMINAL / v_, 0.8f, 1.5f); }
  bool low() const { return PIN_VBAT >= 0 && v_ < 6.6f; }
 private:
  float v_ = VBAT_NOMINAL;
};
