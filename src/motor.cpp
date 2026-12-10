#include "motor.h"
#include "config.h"
#include "motor_map.h"

namespace {
constexpr int CH_L_IA = 0, CH_L_IB = 1, CH_R_IA = 2, CH_R_IB = 3;
constexpr uint32_t MAXDUTY = (1u << PWM_BITS) - 1;

void pwmAttach(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(int pin, int ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void drive1(int pinIA, int chIA, int pinIB, int chIB, float duty) {
  duty = constrain(duty, -1.f, 1.f);
  uint32_t d = (uint32_t)(fabsf(duty) * MAXDUTY + 0.5f);
  if (duty >= 0) { pwmWrite(pinIA, chIA, d); pwmWrite(pinIB, chIB, 0); }
  else           { pwmWrite(pinIA, chIA, 0); pwmWrite(pinIB, chIB, d); }
}
}  // namespace

void motorsBegin() {
  pwmAttach(PIN_L_IA, CH_L_IA); pwmAttach(PIN_L_IB, CH_L_IB);
  pwmAttach(PIN_R_IA, CH_R_IA); pwmAttach(PIN_R_IB, CH_R_IB);
  motorsStop();
}

void motorsDriveRaw(float dl, float dr) {
  drive1(PIN_L_IA, CH_L_IA, PIN_L_IB, CH_L_IB, MOTOR_L_SIGN * dl);
  drive1(PIN_R_IA, CH_R_IA, PIN_R_IB, CH_R_IB, MOTOR_R_SIGN * dr);
}

void motorsDrive(float ul, float ur, float dead) {
  if (dead < 0.f) dead = MOTOR_DEADZONE;
  motorsDriveRaw(sbr::dutyFromCommand(ul, dead), sbr::dutyFromCommand(ur, dead));
}

void motorsStop() { motorsDriveRaw(0.f, 0.f); }
