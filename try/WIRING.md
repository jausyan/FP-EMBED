# Encoder bench test (try/)

Goal: verify both JGA25-370 encoders work **before** building the robot. Wire it, flash, turn the wheel/shaft by hand, watch the serial monitor.

![wiring](wiring.svg)

## Wiring table

JGA25 6-pin connector (from `../ref/JGA-PINOUT.jpg`), same pin numbers for both motors:

| JGA25 pin | Function | Left motor goes to | Right motor goes to |
|---|---|---|---|
| 1 | M− | L298 **OUT1** | L298 **OUT3** |
| 2 | Encoder GND | ESP32 **GND** | ESP32 **GND** |
| 3 | Encoder A | ESP32 **GPIO34** | ESP32 **GPIO32** |
| 4 | Encoder B | ESP32 **GPIO35** | ESP32 **GPIO13** |
| 5 | Encoder 3V3 | ESP32 **3V3** | ESP32 **3V3** |
| 6 | M+ | L298 **OUT2** | L298 **OUT4** |

ESP32 to HW-095 (L298N):

| ESP32 | L298 | Use |
|---|---|---|
| GPIO25 | IN1 | left forward PWM |
| GPIO26 | IN2 | left reverse PWM |
| GPIO27 | IN3 | right forward PWM |
| GPIO33 | IN4 | right reverse PWM |
| GND | GND | common ground (required) |

Motor supply: battery + to L298 `+12V`, battery − to L298 `GND` **and** to the ESP32 GND. Same pins as `../FINAL-PLAN.md`, so the wiring carries over to the robot.

## Rules
- **Encoder pin 5 gets 3V3 only.** Motor voltage there destroys the encoder.
- Keep the **ENA/ENB jumpers on**. Remove the **5V-EN jumper** and leave the L298 5V pin unconnected (the ESP32 is powered over USB).
- GPIO34/35 are input-only with no pull-ups (GPIO32/13 enable the internal one). JGA25 boards usually drive the lines themselves; if `bad` keeps growing, add 10 kΩ from A and B to 3V3.
- **Hand-turn test needs no battery at all**: the encoder only needs 3V3 and GND. Connect the battery only for the PWM drive test.

## Run
```
pio run -t upload && pio device monitor      # from this try/ folder
```
Set `GEAR_RATIO` in `src/main.cpp` to the value printed on your motor (default 34).

Output, every 200 ms:
```
L cnt=   1520   55.0 Hz    19.4 rpm  FWD  bad=0   R cnt=  0   0.0 Hz   0.0 rpm  STOP bad=0
```
- Turn a shaft by hand: `cnt` must change, `Hz`/`rpm` follow your speed, `FWD`/`REV` follows direction, `bad` stays 0.
- A motor that shows nothing: check pins 2, 3, 4, 5 of that motor (swap A/B only flips the direction).
- Keys in the monitor: `z` zero counts, `1`…`9` drive both motors at 10…90 % PWM (20 kHz), `r` toggle direction, `0` stop. Encoder counts then show the real motor speed under power.

## Left motor only, ESP32 DevKit V4 (current bench setup)
GPIO numbers are chip-level, so the code does not change. Find these pins by their printed label on the board (the physical position differs between DevKit versions):

| Board label | Connects to |
|---|---|
| **5V** (this board has no "VIN" label) | buck OUT+ (5.0 V). Do **not** also plug USB in while the buck feeds it |
| **GND** (any) | ground bus: battery −, buck IN−/OUT−, L298N GND, JGA25 pin 2 |
| **3V3** | JGA25 pin 5 only |
| **IO34** | JGA25 pin 3 (encoder A) |
| **IO35** | JGA25 pin 4 (encoder B) |
| **IO25** | L298N IN1 |
| **IO26** | L298N IN2 |

L298N: OUT1 to JGA25 pin 1, OUT2 to JGA25 pin 6, `+12V` to battery +, **`GND` to the ground bus (do this first)**, ENA jumper on, 5V-EN jumper removed. Leave IN3/IN4/ENB unused (ENB jumper on is fine).
Order: ground bus first, then flash over USB with nothing else attached, then encoder, then L298N logic wires, motor battery last.
