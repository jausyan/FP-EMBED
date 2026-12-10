// L298N (or L9110S) dual H-bridge driven as: speed = PWM on ONE input while the other is held LOW
// (L298N: ENA/ENB jumpers stay on; keep the 5V-EN jumper ON and the 5V pin unconnected).
//   forward : IA = PWM, IB = 0        reverse : IA = 0, IB = PWM        stop : both 0 (L298 = brake, L9110S = coast)
#pragma once
#include <Arduino.h>

void motorsBegin();
// u in [-1, 1] = fraction of the battery voltage (dead zone compensation is applied inside).
void motorsDrive(float uLeft, float uRight, float dead = -1.f);   // dead < 0: use MOTOR_DEADZONE
void motorsStop();
// raw duty without the dead-zone map (used by motor_test to measure the dead zone)
void motorsDriveRaw(float dutyLeft, float dutyRight);
