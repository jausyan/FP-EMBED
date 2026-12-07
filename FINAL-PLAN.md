# FINAL PLAN — Self-Balancing Robot (IMU + wheel encoders, JGA25 motors)

Source: `ref/Guidebook Final Project Sistem Tertanam.pdf`
Hardware: ESP32-WROOM · MPU6050 · **2 × JGA25-370 12 V with encoder** · L298 H-bridge · 5-channel IR array
Chassis (3D-printable, 3 layers): **`CHASSIS.md`** + `cad/stl/`. Firmware: **`src/`**, tests: **`test/`**, simulator: **`test/sim/`**.

> This replaces the earlier "Option 1 (IMU only, yellow TT motors)" plan. With encoder motors the robot is **Option 2** of `PLAN.md`: the IMU gives the tilt, the encoders give speed and position.

---

## 1. The mission and how we meet it

### 1.1 The track (guidebook §3.2, figure)

```
 ●━━━━━━━━━━━━━━●━━╮ ╭━╮ ╭━●━╮ ╭━╮ ╭━●
 blue          red    ╰━╯ ╰━╯   ╰━╯ ╰━╯  red
 START          CP1   (wavy section)  CP2 ... CP3
```

A thick black line on the floor: straight from the blue start dot to checkpoint 1 (red dot), then a wavy section with checkpoints 2 and 3. (Read from the picture: confirm line width, floor colour and the dots on the real track.)

| Result | Score |
|---|---|
| Stands at the blue dot without falling | 80 |
| Reaches checkpoint 1 | 85 |
| Reaches checkpoint 2 | 90 |
| Reaches checkpoint 3 | 100 |

The guidebook says the robot must be moved through the track **by remote control** (§3.2, step 4), so the robot has **two modes** on the same balance loop:

| | **Mode 1: RC (web app)** | **Mode 2: Autonomous (IR)** |
|---|---|---|
| Who steers | Human, phone control panel | IR line array + software |
| Who sets speed | Human (joystick) | Software (slower in curves) |
| Balance | ESP32, always | ESP32, always |
| Purpose | **Rule-compliant run, and the fallback** | Extra, more repeatable on the waves |

The balance loop is identical in both modes; the modes only decide two numbers: **speed (m/s)** and **turn rate (rad/s)**. Because the encoders measure real speed, those are real units now. Touching the joystick during Mode 2 returns to Mode 1.

---

## 2. Components

| # | Component | Exact type | Key spec | Qty | Role |
|---|---|---|---|---|---|
| 1 | Microcontroller | **ESP32-WROOM-32 DevKit** | 240 MHz dual core, WiFi, 3.3 V logic | 1 | Control loop, WiFi panel, line follower |
| 2 | IMU | **GY-521 (MPU6050)** | 3-axis accel + gyro, I²C | 1 | Tilt angle + tilt rate |
| 3 | Motors | **JGA25-370 DC gear motor, 12 V, with Hall encoder, 6-pin** (check the gear ratio printed on yours; 150–300 rpm is ideal) | Ø25 mm, 4 mm D-shaft, 11 pulses/rev/channel on the motor shaft, encoder supply 3.3–5 V | 2 | Wheels + wheel speed/position |
| 4 | Wheels | **65 mm rubber wheel for the JGA25 (4 mm D-bore hub)** | about 26 mm wide | 2 | |
| 5 | Motor driver | **L298N dual H-bridge module** (red board, with heatsink) | 5–35 V, 2 A per channel, ~1.8 V voltage drop per channel, ENA/ENB enable pins | 1 | Drives both motors. Keep the ENA/ENB jumpers **on** |
| 6 | Line sensor | **TCRT5000 5-channel array, digital outputs** | 3.3–5 V | 1 | Mode 2 |
| 7 | Battery | **2S LiPo 7.4 V ≥ 1000 mAh** (a 2×18650 holder also fits now) | 6.0–8.4 V | 1 | Power |
| 8 | Regulator | **MP1584EN buck**, set to **5.0 V** first | ≥ 1 A | 1 | ESP32 VIN |
| 9 | Power switch | slide switch ≥ 2 A | | 1 | |
| 10 | Capacitors | **470 µF / 16 V** + **100 nF** | | 1 + 1 | Across the L298 +12V terminal and GND |
| 11 | Resistors | **10 kΩ** | | 4 | Pull-downs on the four L298 IN1–IN4 inputs |
| 12 | Resistors (optional) | **20 kΩ + 10 kΩ** | divider ratio 3 | 1 + 1 | Battery voltage measurement (GPIO32) |
| 13 | Chassis | 3D-printed fins + plates (`CHASSIS.md`) + M3 screws | 193 × 65 × 150 mm | 1 | |
| 14 | Circuit board | **Perfboard 7 × 9 cm, cut to 5 × 9 cm**, female headers | | 1 | Neat circuit (bonus for tidy wiring) |
| 15 | Wiring | **AWG 22–24 silicone wire**, JST/XT30 battery connector, heat-shrink | | — | |
| 16 | Phone | any with a browser | | 1 | Web panel |

Notes:
- **Why a 12 V motor on 7.4 V works:** the controller thinks in "fraction of battery voltage", so it adapts. Top speed is about 45 % of the rating with the L298 (about 60 % with a lower-drop driver), which is enough for a balancing robot. **Do not use 3S**: the L9110S is limited to 12 V and a full 3S pack is 12.6 V.
- **L298 drops about 1.8 V:** its bipolar bridge loses roughly 1.8 V, so on a 2S pack (7.4 V) the motors see only about 5.6 V at full PWM. That is about 45 % of the 12 V rating: enough for balancing and the slow track, but with less margin. A **3S LiPo (11.1 V) suits the L298 much better** (it accepts up to 35 V; the MP1584 takes up to 28 V): change `VBAT_NOMINAL` to 11.1 and the battery divider to 30 kΩ + 10 kΩ (`VBAT_DIVIDER` 4.0) in `config.h`, and re-run `motor_test`. 2S works too, the sim covers both.
- **L298 current and heat:** 2 A per channel is plenty for the JGA25 (stall at 7.4 V is about 1.2 A). The module gets warm (about 2 V × current): keep its heatsink uncovered and **never hold a wheel still while powered**.
- **Module jumpers:** leave the **ENA and ENB jumpers on** (enable always high), and **remove the 5V-EN jumper** (or at least do not connect the module's 5V pin to anything): the ESP32 is powered by the MP1584, not by the L298.
- **Size:** 193 mm wide (limit 200), 150 mm tall (limit 300). The width is set by the motor length; see `CHASSIS.md`.
- **Battery warning:** never discharge a 2S pack below 6.0 V; use a LiPo-safe charger. The panel shows the voltage if the divider is fitted.

---

## 3. Wiring

### 3.1 Power

```
 ┌─────────────────┐    ┌────────┐
 │ Battery 2S 7.4V ├─(+)┤ Switch ├───────┬──────────────────────┐
 └────────┬────────┘    └────────┘       │                      │
          │(−)                           │ 7.4 V                │ 7.4 V
          │                          ┌───▼───────────┐     ┌────▼─────────────────┐
          │                          │ MP1584 buck   │     │ L298N  +12V terminal │
          │                          │ IN 7.4 → 5.0V │     │ 470µF + 100nF to GND │
          │                          └───┬───────────┘     └──────────────────────┘
          │                              │ 5.0 V
          │                              └────────► ESP32 VIN
          └────── GND bus: battery−, buck−, ESP32, L298N, MPU6050, encoders, IR array (ALL JOINED)

   ESP32 3V3 pin feeds: MPU6050 VCC, both encoders (pin 5 "3V3 Encoder +"), IR array VCC.
   Optional battery sense:  battery+ ──20k──┬──10k── GND ;  the middle point → GPIO32
```

> Set the buck output to 5.0 V **with a multimeter before** connecting the ESP32. Do not power from USB and the buck at the same time: switch the robot off when flashing.

### 3.2 JGA25 6-pin connector (from `ref/JGA-PINOUT.jpg`)

| Pin | Label | Connect to |
|---|---|---|
| 1 | **M1 motor −** | L298 output **OUT1** (left motor) / **OUT3** (right motor) |
| 2 | **GND encoder −** | GND bus |
| 3 | **Encoder A phase** | ESP32 GPIO (see below) |
| 4 | **Encoder B phase** | ESP32 GPIO (see below) |
| 5 | **3V3 encoder +** | ESP32 **3V3** (never the motor battery!) |
| 6 | **M1 motor +** | L298 output **OUT2** (left motor) / **OUT4** (right motor) |

The motor pair (pins 1 and 6) only sets the spin direction; the firmware has `MOTOR_x_SIGN` to fix a wrong direction without re-soldering. The encoder is powered separately from the motor: **applying the motor voltage to pin 5 destroys the encoder.**

> Full wiring diagram: `wiring_scheme.svg` (also `assets/wiring_scheme.png`).

### 3.3 Signals

```
                    ┌────────────────────────┐
   MPU6050 (I²C) ◄──┤ GPIO21 SDA             │
                    │ GPIO22 SCL             │
                    │                        │
   L298N  ◄─────────┤ GPIO25 → IN1  (Left forward PWM)     ┐ each pin also has
                    │ GPIO26 → IN2  (Left reverse PWM)    │ a 10kΩ pull-down
                    │ GPIO27 → IN3  (Right forward PWM)   │ to GND
                    │ GPIO33 → IN4  (Right reverse PWM)   ┘
                    │                        │
   Left encoder  ──►┤ GPIO34 ← A   GPIO35 ← B   (input-only pins)
   Right encoder ──►┤ GPIO36 ← A   GPIO39 ← B   (input-only pins)
                    │                        │
   IR array ───────►┤ GPIO16 ← DO1 (far left)   GPIO17 ← DO2   GPIO18 ← DO3 (centre)
                    │ GPIO19 ← DO4              GPIO23 ← DO5 (far right)
   Battery divider ►┤ GPIO32 (optional)      │
   Status LED       │ GPIO2  (on-board)      │
                    └────────────────────────┘
```

| ESP32 pin | Connects to | Function |
|---|---|---|
| GPIO21 / GPIO22 | MPU6050 SDA / SCL | I²C, 400 kHz |
| 3V3 | MPU6050 VCC, encoder pin 5 (×2), IR VCC | Sensor power |
| GPIO25 / GPIO26 | L298 IN1 / IN2 | Left motor forward / reverse PWM (20 kHz) |
| GPIO27 / GPIO33 | L298 IN3 / IN4 | Right motor forward / reverse PWM (20 kHz) |
| each of those 4 | 10 kΩ to GND | Pull-down: motors stay still during boot |
| GPIO34 / GPIO35 | Left encoder A / B | Quadrature, interrupts |
| GPIO36 (`VP`) / GPIO39 (`VN`) | Right encoder A / B | Quadrature, interrupts |
| GPIO16, 17, 18, 19, 23 | IR DO1 … DO5 | Line array, left to right |
| GPIO32 | battery divider middle | Optional ADC |
| GPIO2 | LED | Status |
| VIN | buck 5 V | Power |
| GND | everything | **Common ground** |

GPIO14 (outputs PWM during boot) and GPIO12 (strap pin) are deliberately **not** used for the motors. GPIO34–39 have no internal pull-ups; the JGA25 encoder board drives its outputs itself. If `test/encoder_test` shows a growing `bad` counter, add 10 kΩ pull-ups from each encoder signal to 3V3. All pins exist on both the 30-pin and 38-pin DevKit; check the labels of your board before soldering.

**What is different from an L9110S?** The L298N module has two extra pins per channel, **ENA / ENB** (enable), and the screw terminals are labelled `+12V`, `GND`, `OUT1–OUT4`. We do **not** spend GPIO on them: the ENA/ENB jumpers stay on, so the bridge is always enabled and the speed is PWM on **IN1 / IN3** (forward) or **IN2 / IN4** (reverse) with the other input held LOW. So the wiring is the same four GPIO wires as before; only the labels and the supply terminal change. (If you remove the jumpers and drive ENA/ENB with PWM instead, the code needs 2 more pins and a change in `motor.cpp`.)

| Wanted | IN1 (IN3) | IN2 (IN4) |
|---|---|---|
| Forward at speed `s` | PWM(`s`) | LOW |
| Reverse at speed `s` | LOW | PWM(`s`) |
| Stop | LOW | LOW (L298 brakes the motor; an L9110S would coast) |

L298 inputs accept the ESP32's 3.3 V outputs (threshold about 2.3 V). The 10 kΩ pull-downs keep the inputs low while the ESP32 boots.

---|---|---|
| Forward at speed `s` | PWM(`s`) | LOW |
| Reverse at speed `s` | LOW | PWM(`s`) |
| Stop | LOW | LOW |

---

## 4. How the balancing works (new approach)

### 4.1 Why encoders change everything

An IMU alone knows the **tilt** but not how fast the robot rolls or where it is, so the Option-1 robot creeps and its speed depends on battery and floor. With the JGA25 encoders we **fuse** both sensors:

| Quantity | Sensor | Used for |
|---|---|---|
| tilt θ | gyro + accelerometer (Kalman filter) | inner balance loop |
| tilt rate ω | gyro | damping (D term) |
| wheel speed relative to the body ψ̇ | encoders | back-EMF compensation, heading |
| **ground speed v** | **encoders + gyro:** `v = r·(ψ̇ + ω)` | speed loop, position hold |
| heading | encoder difference: `r·(ψR − ψL)/track` | drive straight, turn |

The body pitch rate ω is added to the encoder rate because the encoder measures the wheel **relative to the body**: when the body tips forward the wheel rotates forward with it. Without this correction the speed would be wrong exactly while balancing.

### 4.2 The whole controller (200 Hz, `src/control/balance.h`)

```
 gyro ──────────────┐
 accel ─┬─ |a| gate ─┤  PitchKalman ─► θ, ω ─────────────────────────────────┐
        │            └─ (angle, gyro bias)                                    │
        └─ cart-acceleration correction ◄── a_cart = d(v)/dt (from encoders)  │
 encoders ─► ψ̇L, ψ̇R ─► v = r(ψ̇ + ω) ─► low-pass 8 Hz ─┐                     │
                          heading ─────────────────────┼──┐                   │
                                                       ▼  │                   ▼
 speed command ─► ramp ─► [ speed PI ] ─► lean command θref ─► [ angle PD, D = gyro ] ─► u_bal
 (joystick / line)                                                                │
 turn command ─► [ yaw PI on gyro-z, heading hold from encoders ] ─► u_turn       │
                                                                                  ▼
   u_left  = u_bal − u_turn + kBemf·ψ̇L ──► dead-zone map ─► ×(7.4 V / battery) ─► PWM
   u_right = u_bal + u_turn + kBemf·ψ̇R
```

**The three loops**

1. **Angle loop (inner, 200 Hz).** `u = Kp·(θ − θref) + Kd·ω`. The derivative comes straight from the gyro, so there is no noise amplification and no kick when the command changes.
2. **Speed loop (outer).** `θref = Kvp·(vref − v) + Kvi·∫(vref − v)`. To go faster the robot leans forward; to stop it leans back. Its integral is the **position error**, so with the stick released the robot **holds its place** instead of creeping. The speed command is ramped (0.8 m/s²) for smooth starts and stops.
3. **Yaw loop.** A PI on the gyro-z rate. With no turn command, a P loop on the **encoder heading** keeps the robot **driving straight**.

**Noise filtering (why it runs smoothly)**

| Stage | What it removes |
|---|---|
| MPU6050 digital low-pass 42 Hz | vibration from the motors and gears |
| **Kalman filter** (angle + gyro bias) | gyro drift and accelerometer noise; also estimates the gyro bias online |
| **Accelerometer gating:** measurement noise grows with `(\|a\| − 1 g)²`, and the sample is ignored above 0.5 g off | jolts, collisions, hard acceleration |
| **Cart-acceleration correction:** `a_cart` from the encoders is removed from the accelerometer angle | the accelerometer reads "no tilt" while the robot accelerates (cuts the angle error 5×, see 4.4) |
| Gyro 40 Hz low-pass on the D term | high-frequency noise into the motors |
| Encoder speed 8 Hz low-pass; x4 quadrature at 1496 counts/turn | count quantisation at low speed |
| Derivative on measurement, set-point ramps, anti-windup | kicks and integrator wind-up |
| **Back-EMF feed-forward** `kBemf·ψ̇` | the motor's own speed-dependent voltage loss: the torque now follows the command at any speed (without it the sim robot falls) |
| **Smooth dead-zone map** | static friction: the dead-zone offset is faded in over the first 4 % of the command, so tiny commands do not buzz |
| Battery compensation (optional divider) | gains stay valid while the battery sags |

### 4.3 Tuning: simulation first, then the real robot

`test/sim/sim.cpp` simulates the nonlinear two-wheel pendulum, geared motors (back-EMF, friction, driver drop), a noisy IMU, quantised encoders, a one-sample delay and **runs the same controller code** as the firmware.

1. `test/sim/lqr_seed.py` linearises the model, solves an LQR and converts it to the PID structure (starting gains).
2. `test/sim/tune.py` refines them by Nelder-Mead over **5 plants** (mass ±20 %, battery 6.8–8.2 V, 2× vibration, more friction, gyro bias): the cost is tilt error + control jitter + speed tracking. Result in `src/control/tuned.h`:

| Gain | Value | Meaning |
|---|---|---|
| `kp` | 9.25 | output (fraction of battery) per rad of tilt |
| `kd` | 0.22 | per rad/s of tilt rate |
| `kvp`, `kvi` | 0.34, 0.084 | lean (rad) per m/s and per m |
| `kyp`, `kyi` | 0.25, 0.63 | yaw loop |
| `kBemf` | 0.097 | ≈ 1 / no-load wheel speed in rad/s |

![simulation](assets/sim_balance.png)

Simulated result (nominal plant with the **L298** drop and dead zone): the tilt error stays around 1° RMS (5° peak in the speed steps), a 23 °/s push at t = 3 s is absorbed within 1.2°, speed steps are followed with an RMS error of 0.09 m/s, the heading holds, and the command jitter is 2 % per sample. The stock gains also survive a plant without the L298 drop, ±50 % on `kp`, ±30 % on `kBemf`, 3 samples of delay and 3× noise.

> **The simulation is a model, not your robot.** The gains are a *good starting point*; the real motor, gear friction and weight differ. Run the hardware tests, enter your own gear ratio, then fine-tune live (below). To re-tune for other motors, edit the `plant.*` numbers in `sim.cpp` (or pass them on the command line) and run `tune.py`.

### 4.4 Sensor-fusion check (from the simulation)

| Estimator | Tilt estimation error (RMS, with speed steps) |
|---|---|
| Kalman, accelerometer only | 0.60° |
| **Kalman + encoder cart-acceleration correction** | **0.11°** |

### 4.5 Live PID tuning on the robot

The panel (**PID tuning** section) and the serial console change gains **while the robot balances**, and **Save to flash** keeps them across reboots (`reset` on the serial console returns to `tuned.h`). Serial: `kp=9.5`, `get`, `save`, `plot` (Serial Plotter stream), `arm`, `stop`.

Order of tuning, always with a hand near the robot:

1. **Hardware tests** (section 7): directions, dead zone, `kBemf`, encoder counts per turn.
2. Arm it with the stock gains. If it **buzzes or vibrates**: lower `kd` by 20 %. If it **falls slowly with a growing oscillation**: raise `kd` by 20 %, then `kp`.
3. Set `trim` until it stands without drifting (the speed loop already corrects small errors).
4. Speed loop: if it **surges back and forth** when standing, lower `kvi`; if it **drifts away** and is slow to come back, raise `kvi`; `kvp` adds damping to the speed.
5. Yaw: if it **wobbles in a straight line**, lower `kyp`; if it **veers**, raise `kyi`.
6. Mode 2 gains in `navigator.h` (`NavParams`) last.
7. Copy the final values into `tuned.h`, commit and tag.

---

## 5. Software structure

```
src/
├── main.cpp          core-1 control task (200 Hz), core-0 web, serial console
├── config.h          pins, directions, IMU axes, gear ratio, wheel size, WiFi
├── control/          portable C++, also compiled by the simulator
│   ├── filters.h     low-pass, slew limiter, PitchKalman (gated)
│   ├── pid.h         PID: D on measurement, anti-windup
│   ├── motor_map.h   smooth dead-zone compensation
│   ├── balance.h     fusion + speed / angle / yaw loops + arming state machine
│   └── tuned.h       the tuned gains (output of test/sim)
├── imu.{h,cpp}  encoder.{h,cpp}  motor.{h,cpp}  battery.h     hardware layer
├── navigator.h       Mode 2: 5-channel line position -> speed + turn commands
├── web_panel.{h,cpp}, panel_html.h   Mode 1: WiFi AP, WebSocket, the phone panel
├── settings.h        parameter table, flash storage (NVS)
└── shared.h          data between the two cores
test/
├── imu_test/  motor_test/  encoder_test/  ir_test/     hardware tests (pio run -e <name>)
└── sim/                                                  native simulator + tuner
platformio.ini        envs: balance (main), imu_test, motor_test, encoder_test, ir_test
```

Build and flash with PlatformIO: `pio run -e balance -t upload`. The control task runs on core 1 with high priority and is released every 5 ms by `vTaskDelayUntil`, so WiFi cannot disturb it (core 0). All five PlatformIO environments build without errors, and the controller passes the simulation, but **nothing has been flashed or run on real hardware yet**.

### 5.1 Start-up sequence

```
POWER ON ─► CALIBRATE gyro (2 s, keep still, LED fast) ─► DISARMED (wheels off)
   ─► press ARM, hold the robot upright ─► WAIT_UPRIGHT (LED medium: within ±3° for 0.5 s)
   ─► RUNNING (soft start over 0.5 s, LED solid) ─► release it
```

Safety: tilt above 35° disarms; an I²C failure disarms; the joystick failsafe (no message for 300 ms) commands speed 0 so the robot stays standing; **STOP** disarms in every mode.

### 5.2 Mode 1: RC with the web app

The ESP32 creates its own hotspot (SSID `SBR-Kelompok`, password in `config.h`). The phone joins it and opens `http://192.168.4.1`: no router or internet needed.

| Element | Function |
|---|---|
| ARM / STOP | arm (hold upright) / emergency stop |
| Mode 1 RC / Mode 2 AUTO | switch modes at any time |
| Touch joystick | up/down = speed (±0.4 m/s), left/right = turn (±2.2 rad/s), 20 Hz |
| Telemetry + tilt plot | tilt, speed, motor command, line position, state, battery |
| PID tuning | live sliders for every gain, **Save to flash** |

WebSocket messages: `J,x,y` · `M,0|1` · `A,1` · `S` · `P,name,value` · `SAVE` · `GET`; the robot sends `T,tilt,speed,u,state,mode,vbat,linepos,lost` at 10 Hz and `D,name,value,min,max` for the sliders.

### 5.3 Mode 2: line following

The five digital outputs get the weights +2, +1, 0, −1, −2 from left to right, `position = Σ(weight·on)/Σ(on)`, and the navigator outputs

```
yaw_rate = Kp·position + Kd·d(position)/dt          // the balance loop turns the robot by this rate
speed    = Vmax − (Vmax − Vmin)·|position|/2        // slower in curves  (0.25 → 0.10 m/s)
```

Line lost for less than 0.4 s (red dots, small gaps): keep turning toward the last side at the minimum speed. Lost for more than 1 s: stop and stand. All five sensors on (crossing or wide mark): go straight. The speed is real (m/s, from the encoders), so it does not change with the battery any more.

> The IR array needs a mount on the chassis (not designed yet). Keep it 3–5 cm in front of the axle, 5–8 mm above the floor at the driving lean, centred between the wheels. The logic level for "black" is `IR_ACTIVE_HIGH` in `config.h`.

---

## 6. Risks

| Risk | Mitigation |
|---|---|
| Simulated gains do not fit the real robot | Live tuning panel, tuning order in 4.5, stock gains are robust (±50 % on `kp`) |
| Wrong gear ratio / counts per turn | `encoder_test`: turn a wheel exactly once, compare with `COUNTS_PER_WHEEL_REV` |
| Wrong wheel / encoder direction → runs away | `motor_test` (wheels in the air) tells which sign to flip; do it before the first balance |
| Encoder noise or missed edges | `bad` counter in `encoder_test`; 10 kΩ pull-ups to 3V3 |
| Motor tail / chassis dimensions differ from the assumed JGA25 numbers | Fit-test print first (`CHASSIS.md`) |
| L298 voltage drop (~1.8 V) makes the motors slow / the dead zone big on 2S | `motor_test` measures both; consider 3S (see section 2); the controller works in fraction of battery voltage |
| L298 heat | heatsink uncovered, never hold a wheel while powered |
| ESP32 brown-out when the motors start | buck for logic, 470 µF across the L298 supply, shared GND, pull-downs |
| WiFi lag or drop | 300 ms failsafe; control runs on its own core |
| IMU vibration | foam-tape mount, 42 Hz DLPF, Kalman gating, gyro D term |
| Battery sag | voltage divider compensation, charge fully before each run |
| Red dots look like gaps (Mode 2) | 0.4 s hold with the last steering |
| Not enough time for Mode 2 | Mode 1 is complete on its own |

---

## 7. Test and build plan

| Step | Program | Passes when |
|---|---|---|
| 0 | `cd test/sim && g++ -O2 -std=c++17 -I../../src/control sim.cpp -o sim && ./sim` | prints `fell=0` (checks the controller code on the PC) |
| 1 | `imu_test` | gyro offset small; leaning **forward** makes `kalman` positive; shaking shows the Kalman rejecting accelerometer spikes |
| 2 | `encoder_test` | rolling a wheel **forward** counts up; one turn = `COUNTS_PER_WHEEL_REV`; `bad` stays 0 |
| 3 | `motor_test` (wheels in the air) | direction OK; prints `MOTOR_DEADZONE` and `kBemf` → put them into `config.h` / `tuned.h` |
| 4 | `ir_test` | the five bits follow the black line; polarity known |
| 5 | `balance` firmware, panel | holds the stand for ≥ 30 s (**score 80**) |
| 6 | + Mode 1 | drives the straight and the waves from the phone (**the guaranteed run**) |
| 7 | + Mode 2 | follows the line through the waves |
| 8 | trials | N runs for the README table (distance, time, success / fall) |

### Schedule

| Date | Goal |
|---|---|
| Sun 6 Dec | Print and assemble the chassis (fit test first), wire power and signals |
| Mon 7 Dec | Tests 1–4, enter measured numbers |
| Tue 8 Dec | Balancing stable (**80**) |
| Wed 9 Dec | Panel driving, tuned. **Tag the safe fallback** |
| Thu 10 Dec | Mode 2 on a taped line like the real track |
| Fri 11 Dec | Freeze code, trials, video, README, **push before 16:00** (aim for 14:00) |
| Sat 12 Dec | Bunker test: full battery, spare battery, screwdriver, spare wheel set-screw, laptop with known-good firmware |

---

## 8. Presentation prep

- Why is the robot an inverted pendulum and unstable without control?
- Why a Kalman filter instead of only the accelerometer or only the gyro? What does gating do?
- Why can the IMU not measure speed, and how do the encoders fix it? (`v = r(ψ̇ + ω)`)
- What do P, I and D do in each loop? Why is the D term taken from the gyro?
- Why a cascade (speed → lean → motor)? What does the integral of the speed loop do? (position hold)
- What is back-EMF compensation and the dead zone? How were they measured? (`motor_test`)
- How do you tune safely? (simulation first, live panel, order of gains)
- How is the 5 ms loop timing guaranteed? (own core, `vTaskDelayUntil`)
- What happens if the phone disconnects, the robot falls, or the IMU fails? (failsafe, disarm)
- How does the IR array find the line, and what happens at a red dot?

## 9. README checklist (guidebook §4.3)

1. Title and group identity 2. Background and goals 3. Hardware and BOM (add the real costs) 4. Block diagram, wiring diagram, pin table, power split (sections 3–5 here) 5. Filtering and control method, final gains (section 4 here) 6. Results: Serial Plotter graphs (`plot` command: raw accelerometer angle vs Kalman), simulation plot, trial table 7. Problems and fixes 8. Conclusion and demo video link.

Save screenshots and photos in `assets/` as you go, not on Friday.
