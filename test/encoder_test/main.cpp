// Encoder test. Wheels may be off the ground. Open the serial monitor at 115200.
// - Turn a wheel FORWARD by hand: its count must go UP. If it goes down flip ENC_x_SIGN in config.h.
// - "bad" must stay 0 (invalid quadrature transitions = noise / loose wire). If it grows, add 10k pull-ups to 3V3.
// - To measure counts per wheel turn: type z (zero), turn the wheel exactly ONE revolution, read the count
//   and compare with COUNTS_PER_WHEEL_REV in config.h (= 11 x 4 x gear ratio).
#include <Arduino.h>
#include "config.h"
#include "encoder.h"

void setup() {
  Serial.begin(115200);
  encodersBegin();
  Serial.printf("expected counts per wheel turn: %.0f\n", COUNTS_PER_WHEEL_REV);
}

void loop() {
  if (Serial.available() && Serial.read() == 'z') encodersReset();
  Serial.printf("L=%ld  R=%ld  (turns: %.3f  %.3f)  bad=%lu\n", (long)encoderLeft(), (long)encoderRight(),
                encoderLeft() / COUNTS_PER_WHEEL_REV, encoderRight() / COUNTS_PER_WHEEL_REV,
                (unsigned long)encoderErrors());
  delay(200);
}
