// Quadrature decoding (x4) of the two JGA25 encoders on GPIO interrupts (both edges of A and B).
// counts() is positive when the wheel rolls FORWARD (ENC_*_SIGN in config.h).
#pragma once
#include <Arduino.h>

void encodersBegin();
int32_t encoderLeft();
int32_t encoderRight();
uint32_t encoderErrors();      // invalid transitions (bounce / missed edges): should stay ~0
void encodersReset();
