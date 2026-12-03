# PLAN — Self-Balancing Robot (Final Project Sistem Tertanam)

Source: `ref/Guidebook Final Project Sistem Tertanam.pdf`

## 1. What we must deliver

- 2-wheel robot that balances itself, drives forward and is controlled by a remote (a phone is OK).
- Battery powered, uses an IMU, max size **20 cm wide × 30 cm tall**.
- Score on the track: stand at start **80** → checkpoint 1 **85** → checkpoint 2 **90** → checkpoint 3 **100**, plus a Q&A presentation.
- Deadlines: build 6–11 Dec. GitHub push **Fri 11 Dec 16:00**. Test **Sat 12 Dec**.
- Repo: `src/`, `test/`, `assets/`, `README.md`.

## 2. The two options at a glance

| | **Option 1: Simple** | **Option 2: Better balance** |
|---|---|---|
| Sensors | MPU6050 (IMU) | MPU6050 **+ 2 wheel encoders** |
| Control | 1 PID loop on tilt angle | Speed loop → tilt loop (cascade) |
| Stands still without drifting | No, it creeps | Yes |
| Drives straight | Hard | Yes |
| Expected score | 80–85 | 90–100 |
| Effort | Low | Medium |

**Plan:** build Option 1 first (it is the safe fallback). Then add the encoders for Option 2 on top of the same code.

---

## 3. Option 1: IMU only (simplest)

### 3.1 Components

| # | Component | Qty | Role |
|---|---|---|---|
| 1 | ESP32 DevKit V1 (30-pin) | 1 | Brain: filter, PID, remote (Bluetooth) |
| 2 | MPU6050 module (GY-521) | 1 | IMU: tilt angle + rotation rate |
| 3 | TB6612FNG motor driver module | 1 | Drives both motors (L298N works but wastes ~2 V) |
| 4 | DC gear motor, 6–12 V (N20 or TT type) | 2 | Wheels |
| 5 | Wheels (fit the motor shaft) | 2 | |
| 6 | Battery 2S (7.4 V) Li-ion / LiPo + holder | 1 | Main power |
| 7 | Buck converter (LM2596 / MP1584) set to 5 V | 1 | Powers the ESP32 |
| 8 | Slide switch | 1 | Main power on/off |
| 9 | Capacitor 470 µF, 16 V | 1 | Across motor power, stops resets |
| 10 | Chassis (acrylic / 3D print / thick cardboard) | 1 | ≤ 20 × 30 cm |
| 11 | Dupont wires, solder, heat-shrink | — | |

### 3.2 Wiring diagram

```
                       POWER
  ┌──────────────┐   ┌────────┐
  │ Battery 7.4V ├─►─┤ Switch ├──┬───────────────────────────────┐
  └──────┬───────┘   └────────┘  │                               │
         │ (−)                   │ (+)                           │ (+)
         │                  ┌────▼─────┐  5V                ┌────▼────────────┐
         │                  │  Buck    ├────► ESP32 VIN     │ TB6612  VM      │
         │                  │ 7.4V→5V  │                    │ (+ 470µF to GND)│
         │                  └────┬─────┘                    └─────────────────┘
         └───────────────────────┴──── ALL GND JOINED TOGETHER ────────────────

                       SIGNALS
  ┌─────────────┐  I2C   ┌──────────┐
  │   ESP32     │        │ MPU6050  │   MPU6050 VCC → ESP32 3V3
  │             │ GPIO21 ├ SDA      │   MPU6050 GND → GND
  │             │ GPIO22 ├ SCL      │
  │             │        └──────────┘
  │             │        ┌───────────────────┐        ┌─────────┐
  │             │ GPIO25 ├ PWMA              │ AO1/AO2├ Motor L │
  │             │ GPIO26 ├ AIN1              │        └─────────┘
  │             │ GPIO27 ├ AIN2   TB6612FNG  │
  │             │ GPIO14 ├ PWMB              │        ┌─────────┐
  │             │ GPIO32 ├ BIN1              │ BO1/BO2├ Motor R │
  │             │ GPIO33 ├ BIN2              │        └─────────┘
  │             │ GPIO13 ├ STBY              │
  │             │ 3V3    ├ VCC (logic)       │
  └─────────────┘  GND   ├ GND               │
                         └───────────────────┘
  Remote: phone ──Bluetooth── ESP32 (no wires)
```

### 3.3 Pin table

| ESP32 pin | Connects to | Function |
|---|---|---|
| GPIO21 | MPU6050 SDA | I²C data |
| GPIO22 | MPU6050 SCL | I²C clock |
| 3V3 / GND | MPU6050 VCC / GND | Sensor power |
| GPIO25 | TB6612 PWMA | Left motor speed |
| GPIO26 | TB6612 AIN1 | Left direction |
| GPIO27 | TB6612 AIN2 | Left direction |
| GPIO14 | TB6612 PWMB | Right motor speed |
| GPIO32 | TB6612 BIN1 | Right direction |
| GPIO33 | TB6612 BIN2 | Right direction |
| GPIO13 | TB6612 STBY | Enable driver (HIGH = on) |
| 3V3 | TB6612 VCC | Driver logic power |
| Battery + (via switch) | TB6612 VM | Motor power |
| Buck 5 V | ESP32 VIN | ESP32 power |
| GND | All GND | **Common ground (must be shared)** |

### 3.4 How it works (short)

1. Read MPU6050 every **5 ms** (200 Hz, hardware timer, no `delay()`).
2. **Complementary filter** mixes gyro (smooth but drifts) and accelerometer (no drift but noisy):
   `angle = 0.98 × (angle + gyro × dt) + 0.02 × accel_angle`
3. **PID**: `output = Kp × error + Ki × ∑error + Kd × gyro_rate`, where `error = target_angle − angle`.
4. Output → PWM on both wheels (+ a small offset to skip the motor deadzone).
5. Remote: leaning the target angle forward makes it drive forward. Adding/subtracting speed between wheels makes it turn.
6. Safety: if tilt > ~35° → motors off.

**Weakness:** the IMU knows tilt only, not speed. The robot slowly drifts and the speed changes with the battery level.

---

## 4. Option 2: IMU + wheel encoders (better balance)

Same as Option 1, but the motors have **built-in encoders**, so the robot also knows how fast the wheels turn. The encoder is listed as optional in the guidebook (§2.5, item 10).

### 4.1 Components

Everything from Option 1, with these changes:

| # | Component | Qty | Change |
|---|---|---|---|
| 4 | **DC gear motor with magnetic encoder** (N20 with encoder, 6–12 V, 2 channels A/B) | 2 | **Replaces** the plain motors |
| — | Everything else (1–3, 5–11) | — | Same as Option 1 |

If your motors have no encoder, you can add a separate rotary encoder to each wheel instead, but built-in is much easier.

### 4.2 Wiring diagram

Power and motor-driver wiring are **exactly the same as Option 1**. Only the encoder wires are new:

```
   Left motor (with encoder)                 Right motor (with encoder)
   ┌───────────────────────┐                 ┌───────────────────────┐
   │ M1, M2 → TB6612 AO1/2 │                 │ M1, M2 → TB6612 BO1/2 │
   │ Enc VCC → ESP32 3V3   │                 │ Enc VCC → ESP32 3V3   │
   │ Enc GND → GND         │                 │ Enc GND → GND         │
   │ Enc A   → GPIO34      │                 │ Enc A   → GPIO36      │
   │ Enc B   → GPIO35      │                 │ Enc B   → GPIO39      │
   └───────────────────────┘                 └───────────────────────┘

   (Rest: ESP32 ↔ MPU6050 ↔ TB6612 ↔ battery/buck as in section 3.2)
```

> GPIO34, 35, 36, 39 are input-only pins. They are fine for encoders. Power the encoders from **3.3 V** (not 5 V) so the signals are safe for the ESP32.

### 4.3 New pins (add to the Option 1 table)

| ESP32 pin | Connects to | Function |
|---|---|---|
| GPIO34 | Left encoder A | Left wheel pulses |
| GPIO35 | Left encoder B | Left wheel direction |
| GPIO36 | Right encoder A | Right wheel pulses |
| GPIO39 | Right encoder B | Right wheel direction |
| 3V3 / GND | Both encoders VCC / GND | Encoder power |

### 4.4 How it works (short)

Same filter and angle loop as Option 1, plus two new loops:

```
 remote speed ─►(−)─► [Speed PI, 50 Hz] ─► target angle ─►(−)─► [Angle PID, 200 Hz] ─► motors
                 ▲                                         ▲
          wheel speed (encoders)                   tilt angle (IMU filter)
```

- **Speed loop:** if the robot rolls forward by itself, it commands a backward lean, so it stops. With no stick input the target speed is 0, so it **holds still**.
- **Steering loop:** compares the gyro Z (turn rate) with the remote's turn command to keep the robot **straight**.
- Encoder counting uses the ESP32 PCNT hardware (or interrupts).
- Bonus: encoder ticks give a **measured travel distance** for the README table.

> Honest note for the presentation: the encoder does not make the *angle* more accurate. It adds *speed and position*, which the IMU cannot measure.

---

## 5. Build steps (same order for both options)

1. **Assemble** chassis. Batteries high, IMU flat and firmly fixed near the wheel axle, wheels tight.
2. **`test/imu_offset`**: read the IMU, find the gyro offset (robot still).
3. **`test/motor_test`**: check both wheels' direction (tilt forward → wheels go forward) and find the deadzone PWM.
4. *(Option 2)* **`test/encoder_test`**: count ticks per wheel turn, check direction sign.
5. **Filter**: plot raw vs filtered angle in the Serial Plotter.
6. **Balance**: tune Kp → Kd → Ki (hold the robot at first).
7. **Remote**: Bluetooth serial from the phone. Failsafe: no data for 300 ms → speed 0.
8. *(Option 2)* **Speed + steering loops**, tune after the angle loop is stable.

## 6. Schedule

| Day | Goal |
|---|---|
| Sun 6 Dec | Collect parts, build chassis, wire everything |
| Mon 7 Dec | All `test/` programs, filter plots |
| Tue 8 Dec | Option 1 balances (**score 80**) |
| Wed 9 Dec | Remote control, drive forward. Tag as the stable fallback |
| Thu 10 Dec | Option 2 loops, tuning on the floor |
| Fri 11 Dec | Freeze code, run trials, record video, write README, **push before 16:00** |
| Sat 12 Dec | Bunker test. Full battery + spare, tools |

## 7. README.md checklist (guidebook §4.3, in order)

1. Title and group identity (group number, names, NRP)
2. Background and goals
3. Hardware spec and BOM (real total cost)
4. Block diagram, wiring diagram, pinout table, power split (logic vs motor)
5. Filtering and control method, final gains, balance angle
6. Results: Serial Plotter graphs (raw vs filtered angle), trial table (distance, time, success/fall)
7. Problems and fixes (deadzone, vibration, centre of gravity, battery drop)
8. Conclusion and demo video link

Put diagrams, photos and plotter screenshots in `assets/` as you go.

## 8. Quick risks

| Risk | Fix |
|---|---|
| ESP32 resets when motors start | Separate buck for the ESP32, 470 µF cap, shared GND |
| Wheel direction wrong → robot runs away | Do `motor_test` before the first balance attempt |
| IMU noise from vibration | Foam-tape mount, IMU low-pass setting, gyro as D term |
| Remote disconnects | Failsafe: target speed = 0 |
| Out of time on Option 2 | Option 1 is already working and tagged |
