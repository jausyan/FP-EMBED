// Motor + encoder test. PUT THE ROBOT ON A STAND: WHEELS MUST SPIN FREELY IN THE AIR. Serial monitor 115200.
// Type  g  to start. For each motor it
//   1. checks the direction: positive duty must give a POSITIVE encoder count (else flip MOTOR_x_SIGN / ENC_x_SIGN),
//   2. finds the DEAD ZONE (smallest duty that turns the wheel)             -> MOTOR_DEADZONE in config.h
//   3. measures the NO-LOAD wheel speed at 100 % duty                       -> kBemf = 1 / speed  (tuned.h or "kBemf=" live)
// Do the measurement with a fully charged battery.
#include <Arduino.h>
#include "config.h"
#include "encoder.h"
#include "motor.h"

static void drive(int side, float duty) {
  if (side == 0) motorsDriveRaw(duty, 0); else motorsDriveRaw(0, duty);
}
static int32_t enc(int side) { return side == 0 ? encoderLeft() : encoderRight(); }

static void test(int side) {
  const char* name = side == 0 ? "LEFT" : "RIGHT";
  Serial.printf("\n=== %s motor ===\n", name);
  // 1 + 2: ramp up slowly
  float dead = -1;
  int32_t c0 = enc(side);
  for (float d = 0.02f; d <= 0.6f; d += 0.01f) {
    drive(side, d);
    int32_t a = enc(side);
    delay(200);
    int32_t moved = enc(side) - a;
    if (((int)(d * 100 + 0.5f)) % 4 == 0) Serial.printf("  duty %.2f -> counts in 200 ms: %ld   (total %ld)\n", d, (long)moved, (long)enc(side));
    if (dead < 0 && abs(moved) >= 6) {
      dead = d;
      Serial.printf("wheel starts to turn at duty %.2f  (counts in 200 ms: %ld)\n", d, (long)moved);
      Serial.println(moved > 0 ? "direction OK: forward duty -> counts UP" :
                                 "DIRECTION WRONG: flip MOTOR_x_SIGN or ENC_x_SIGN in config.h (check by hand with encoder_test)");
      break;
    }
  }
  drive(side, 0);
  if (dead < 0) { Serial.println("the wheel never moved: check wiring / driver power / encoder"); return; }
  delay(500);
  // 3: full speed
  drive(side, 1.0f);
  delay(1500);                                           // spin up
  int32_t a = enc(side);
  uint32_t t0 = millis();
  delay(1000);
  float turnsPerS = (enc(side) - a) / COUNTS_PER_WHEEL_REV / ((millis() - t0) / 1000.0f);
  drive(side, 0);
  float w = fabsf(turnsPerS) * 2.0f * PI;
  Serial.printf("no-load wheel speed at 100%%: %.2f rad/s = %.0f rpm = %.2f m/s\n", w, w * 60 / (2 * PI), w * WHEEL_RADIUS_M);
  Serial.printf(">> MOTOR_DEADZONE ~ %.2f      kBemf ~ %.4f\n", dead, 1.0f / w);
  (void)c0;
}

void setup() {
  Serial.begin(115200);
  motorsBegin();
  encodersBegin();
  Serial.println("Wheels in the air? Type g to start.");
}

void loop() {
  if (!Serial.available()) return;
  int c = Serial.read();
  if (c == 'l') { test(0); Serial.println("\ndone (left only)."); }          // l = left motor only
  else if (c == 'r') { test(1); Serial.println("\ndone (right only)."); }    // r = right motor only
  else if (c == 'g') { test(0); delay(1000); test(1); Serial.println("\ndone. Type g to repeat."); }
}
