// All hardware settings of the robot in one place: pins, directions, mechanical numbers, WiFi.
#pragma once
#include <Arduino.h>

// ============================== PINS (ESP32-WROOM DevKit, 30/38 pin) ==============================
// I2C to the MPU6050 (GY-521)
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;
// L298N H-bridge module. Leave the two ENA / ENB jumpers ON (enable always high): the speed is PWM on ONE of
// the two input pins of a channel while the other is held LOW (same scheme as an L9110S, so only 4 GPIO).
constexpr int PIN_L_IA = 25, PIN_L_IB = 26;     // left  motor: IN1 (forward PWM), IN2 (reverse PWM)   channel A
constexpr int PIN_R_IA = 27, PIN_R_IB = 33;     // right motor: IN3 (forward PWM), IN4 (reverse PWM)   channel B
// JGA25 encoders (3.3 V powered). GPIO34/35/36/39 are input-only: ideal for the encoder signals.
constexpr int PIN_ENC_L_A = 34, PIN_ENC_L_B = 35;
constexpr int PIN_ENC_R_A = 36, PIN_ENC_R_B = 39;
// 5-channel TCRT5000 line array (digital outputs), left -> right, mode 2
constexpr int PIN_IR[5] = {16, 17, 18, 19, 23};
constexpr bool IR_ACTIVE_HIGH = false;           // most modules: DO goes LOW on a dark (black) surface? set true if HIGH on black
constexpr int PIN_LED = 2;
constexpr int PIN_VBAT = 32;                     // optional battery divider (20k top / 10k bottom). -1 = not fitted
constexpr float VBAT_DIVIDER = 3.0f;

// ============================== DIRECTIONS ======================================================
// Flip a sign if a wheel turns the wrong way (motor_test / encoder_test tell you which).
constexpr int MOTOR_L_SIGN = +1, MOTOR_R_SIGN = -1;   // motors face opposite ways: one must be reversed
constexpr int ENC_L_SIGN = +1, ENC_R_SIGN = -1;       // counts must INCREASE when the wheel rolls forward

// IMU mounting: which RAW sensor axis (0=X, 1=Y, 2=Z) points forward / left / up on the robot, and its sign.
// Default: GY-521 flat on the board, its X arrow pointing forward, Z up.  Check with imu_test:
// leaning the robot FORWARD must make "pitch" positive.
constexpr int IMU_FWD_AXIS = 0, IMU_FWD_SIGN = +1;
constexpr int IMU_LEFT_AXIS = 1, IMU_LEFT_SIGN = +1;
constexpr int IMU_UP_AXIS = 2, IMU_UP_SIGN = +1;

// ============================== MECHANICS =======================================================
constexpr float WHEEL_RADIUS_M = 0.0325f;        // 65 mm wheel
constexpr float TRACK_M = 0.167f;                // distance between the wheel contact centres (CHASSIS.md)
constexpr float GEAR_RATIO = 34.0f;              // YOUR motor's ratio (printed on the gearbox / listing)
constexpr float ENC_PPR = 11.0f;                 // pulses per motor revolution per channel (JGA25-370)
constexpr float COUNTS_PER_WHEEL_REV = ENC_PPR * 4.0f * GEAR_RATIO;   // x4 quadrature decoding
// Motor dead zone (fraction of PWM below which the wheel does not turn): measured by motor_test
constexpr float MOTOR_DEADZONE = 0.30f;       // L298: about 0.30 (it loses ~1.8 V); an L9110S would be about 0.10
constexpr float VBAT_NOMINAL = 7.4f;             // 2S LiPo

// ============================== TIMING ==========================================================
constexpr int CONTROL_HZ = 200;
constexpr float CONTROL_DT = 1.0f / CONTROL_HZ;
constexpr int PWM_FREQ = 20000;                  // above hearing, fine for the L9110S
constexpr int PWM_BITS = 10;

// ============================== WIFI (mode 1: RC panel) ========================================
#define WIFI_SSID "SBR-Kelompok"
#define WIFI_PASS "balance123"                   // at least 8 characters; change it
