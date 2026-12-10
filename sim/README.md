# Simulink - Self Balancing Robot PID Tuning

Desktop tool (PyQt5 + matplotlib + OpenGL) to tune the robot's PID **before** touching the hardware.

- **Controller** = a line-by-line Python port of `src/control/*.h` (Kalman fusion, speed PI → angle PD → yaw PI, back-EMF feed-forward, soft start, dead-zone map).
- **Plant** = the nonlinear two-wheel pendulum + geared motors + L298 drop of `test/sim/sim.cpp` (noisy IMU, quantised encoders, actuator delay). With the same settings it gives the same numbers as the C++ sim (RMS tilt ≈ 1.2°).
- **3D view** = the real printed chassis `cad/stl/assembly_preview.stl` plus motors, perfboard, L298, battery and wheels. It pitches about the axle, the wheels roll, the robot drives and turns on a checker floor.

## Run

```bash
cd sim
./run.sh            # first run creates .venv and installs requirements.txt
```

## What is in the window

| Area | |
|---|---|
| **PID tuning** tab | A trackbar + spin box for every gain (kp ki kd · kvp kvi · kyp kyi kHead · kBemf trim · filters). Changes are **live**. Edited values turn orange, ↺ reverts one. **Save current tune…**, Load, Delete, *Firmware defaults*, **Export tuned.h**, *Copy serial commands* |
| **Run / drive** tab | Scenario (standard firmware test, speed step, square/sine speed, turn step, figure eight, periodic push, manual), sim speed 0.1×–8×, virtual joystick, push buttons, pause / restart / single step, auto-restart after a fall |
| **Robot (plant)** tab | Mass, centre-of-mass height, gear ratio, battery V, driver drop, friction, delay, vibration, sensor noise, gyro bias + presets (3S, low-drop driver, heavy, tall, noisy IMU, slow loop, low battery) |
| **Metrics** tab | RMS tilt, max tilt, command jitter, RMS speed error, fall time, a 9-case **robustness sweep**, CSV export, screenshot |
| **Real robot** tab | USB serial console of the ESP32: send the gains (`kp=…`), *save* to flash, *get* (read the robot's gains back into the sliders), ARM / STOP, free console |
| Plots | Tilt (true / Kalman / lean command), speed (ref / true / estimate), motor command, and a 4th plot (yaw rate · position+heading · gyro bias · tilt rate). **Pin current run as reference** overlays a dotted grey run for A/B comparison |

Keys: `W/S ↑/↓` speed · `A/D ←/→` turn · `Space` push forward · `Shift+Space` push back · `P` pause · `R` restart · `Ctrl+S` save tune.
Camera: Follow, Side, Front, Top, Free (mouse: drag rotate, wheel zoom).

Tunes are JSON files in `sim/profiles/` (gains + plant + notes + the metrics at save time). The last session is restored on start.

## Workflow

1. Tune in the simulator until the standard test and the robustness sweep are good.
2. **Save current tune…**, then **Export tuned.h…** and copy it to `src/control/tuned.h`, **or** use the *Real robot* tab to send the gains live and save to flash.
3. Fine-tune on the real robot (order in `FINAL-PLAN.md` §4.5). The sim is a model: set the plant tab to your measured mass, CoM height and gear ratio first.

## Known limit worth knowing

With 2S (7.4 V) + L298 the motors saturate near **0.3 m/s**. A stick command above that makes the simulated robot fall (the joystick default is 0.3 m/s; the phone panel's 0.4 m/s is too much for this combination). The robustness sweep also shows a 6.8 V battery cannot hold the 0.3 m/s test. With a 3S pack (Plant tab → preset *3S 11.1 V*) 0.4–0.5 m/s no longer makes it fall; kBemf still needs re-tuning there because the stock value was fitted for 2S (speed lands at 0.36 instead of 0.4 m/s).
