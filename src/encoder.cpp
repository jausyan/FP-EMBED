#include "encoder.h"
#include "config.h"
#include "driver/gpio.h"

namespace {
struct Enc {
  int pinA, pinB;
  volatile int32_t count;
  volatile uint8_t state;
  volatile uint32_t bad;
  Enc(int a, int b) : pinA(a), pinB(b), count(0), state(0), bad(0) {}
};
Enc encL{PIN_ENC_L_A, PIN_ENC_L_B};
Enc encR{PIN_ENC_R_A, PIN_ENC_R_B};

// state = (A<<1)|B ; index = (old<<2)|new ; +1 / -1 for valid steps, 0 = no change, 2 = invalid jump
const int8_t TABLE[16] = {0, +1, -1, 2, -1, 0, 2, +1, +1, 2, 0, -1, 2, -1, +1, 0};

void IRAM_ATTR isr(void* arg) {
  Enc* e = static_cast<Enc*>(arg);
  uint8_t s = (gpio_get_level((gpio_num_t)e->pinA) << 1) | gpio_get_level((gpio_num_t)e->pinB);
  int8_t d = TABLE[(e->state << 2) | s];
  if (d == 2) e->bad++;
  else e->count += d;
  e->state = s;
}

void attach(Enc& e) {
  pinMode(e.pinA, INPUT);     // GPIO34..39 have no pull-ups: the encoder board drives the lines itself
  pinMode(e.pinB, INPUT);
  e.state = (digitalRead(e.pinA) << 1) | digitalRead(e.pinB);
  attachInterruptArg(e.pinA, isr, &e, CHANGE);
  attachInterruptArg(e.pinB, isr, &e, CHANGE);
}
}  // namespace

void encodersBegin() { attach(encL); attach(encR); }
int32_t encoderLeft() { return ENC_L_SIGN * encL.count; }
int32_t encoderRight() { return ENC_R_SIGN * encR.count; }
uint32_t encoderErrors() { return encL.bad + encR.bad; }
void encodersReset() { encL.count = 0; encR.count = 0; }
