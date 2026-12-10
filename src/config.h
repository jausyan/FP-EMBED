// All hardware settings of the robot in one place: pins, directions, mechanical numbers, WiFi.
#pragma once
#include <Arduino.h>

// ============================== PINS (ESP32-WROOM DevKit, 30/38 pin) ==============================
// I2C to the MPU6050 (GY-521)
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;
// L298N H-bridge module. Leave the two ENA / ENB jumpers ON (enable always high): the speed is PWM on ONE of
// the two input pins of a channel while the other is held LOW (same scheme as an L9110S, so only 4 GPIO).
// Measured with the raw wheel test (m l r), wheels in the air: the L298 inputs are NOT paired 25/26 + 27/33 as wired.
// Left motor: GPIO26 = forward, GPIO33 = reverse.  Right motor: GPIO27 = forward, GPIO25 = reverse.
constexpr int PIN_L_IA = 26, PIN_L_IB = 33;     // left  motor: forward PWM, reverse PWM
constexpr int PIN_R_IA = 27, PIN_R_IB = 25;     // right motor: forward PWM, reverse PWM
// JGA25 encoders (3.3 V powered). GPIO34/35/36/39 are input-only: ideal for the encoder signals.
// The encoder connectors are physically swapped: the LEFT wheel's encoder is on VP/VN (36/39), the RIGHT wheel's on D34/D35.
constexpr int PIN_ENC_L_A = 36, PIN_ENC_L_B = 39;
constexpr int PIN_ENC_R_A = 34, PIN_ENC_R_B = 35;
constexpr int PIN_LED = 2;
// Battery divider on GPIO32 (optional). 3S: 47 k from battery+ to the pin, 10 k from the pin to GND -> ratio 5.7, 12.6 V = 2.2 V.
// If NO divider is fitted set PIN_VBAT = -1 (a floating pin would give garbage and wrong battery compensation).
constexpr int PIN_VBAT = 32;
constexpr float VBAT_DIVIDER = 5.7f;             // (47k + 10k) / 10k.  2S with 20k + 10k would be 3.0

// ============================== DIRECTIONS ======================================================
// Flip a sign if a wheel turns the wrong way (motor_test / encoder_test tell you which).
constexpr int MOTOR_L_SIGN = +1, MOTOR_R_SIGN = +1;   // measured with motor_test: both turned backward with positive duty, so both flipped
constexpr int ENC_L_SIGN = +1, ENC_R_SIGN = -1;       // measured by hand with encoder_test (after the pin swap below): forward = counts UP

// IMU mounting: which RAW sensor axis (0=X, 1=Y, 2=Z) points forward / left / up on the robot, and its sign.
// (A board with the X arrow forward would use axes 0 / 1 / 2 with signs +1 / +1 / +1.)  Check with imu_test:
// leaning the robot FORWARD must make "pitch" positive.
// YOUR mounting: the GY-521 Y arrow points FORWARD, Z up, so the board's X axis points to the robot's RIGHT (left = -X).
constexpr int IMU_FWD_AXIS = 1, IMU_FWD_SIGN = +1;
constexpr int IMU_LEFT_AXIS = 0, IMU_LEFT_SIGN = -1;
constexpr int IMU_UP_AXIS = 2, IMU_UP_SIGN = +1;

// ============================== MECHANICS =======================================================
constexpr float WHEEL_RADIUS_M = 0.0325f;        // 65 mm wheel
constexpr float TRACK_M = 0.167f;                // distance between the wheel contact centres (CHASSIS.md)
constexpr float GEAR_RATIO = 34.0f;              // YOUR motor's ratio (printed on the gearbox / listing)
constexpr float ENC_PPR = 11.0f;                 // pulses per motor revolution per channel (JGA25-370)
constexpr float COUNTS_PER_WHEEL_REV = ENC_PPR * 4.0f * GEAR_RATIO;   // x4 quadrature decoding
// Motor dead zone (fraction of PWM below which the wheel does not turn): measured by motor_test
// Start value of the dead-zone compensation (can be changed live: slider "dead"). TOO BIG makes the wheels chatter forward/backward,
// too small only makes a soft dead band, so start LOW and raise it. motor_test measures the real value (about 0.10-0.25 on 3S + L298).
constexpr float MOTOR_DEADZONE = 0.10f;   // measured by motor_test: left 0.22, right 0.19 (kept a bit lower on purpose)
constexpr float VBAT_NOMINAL = 11.1f;            // 3S LiPo (2S = 7.4). The tuned gains are valid at this voltage
constexpr float VBAT_LOW = 9.9f;                 // warning (panel badge) below this (3.3 V per cell)
constexpr float VBAT_ARM_MIN = 9.3f;             // while NOT balancing (motors off = pack at rest): below this ARM is refused (3.1 V per cell)
constexpr float VBAT_CUTOFF = 7.8f;              // while balancing the pack sags under motor current: disarm only if the filtered value stays below this...
constexpr uint32_t VBAT_CUTOFF_MS = 2000;        // ...for this long (a fall or a hard push must not lock the robot out)

// ============================== TIMING ==========================================================
constexpr int CONTROL_HZ = 200;
constexpr float CONTROL_DT = 1.0f / CONTROL_HZ;
constexpr int PWM_FREQ = 8000;                   // lowered from 20 kHz to test the brown-out resets (audible whine; the L298 is happier at <= 10 kHz)
constexpr int PWM_BITS = 10;

// ============================== WIFI (RC panel) ========================================
#define WIFI_SSID "SBR-Kelompok"
#define WIFI_PASS "balance123"                   // at least 8 characters; change it
