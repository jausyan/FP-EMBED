"""Flash bundle: everything a later session needs to put a simulated tune on the real robot, in ONE folder.

sim/output/<name>/
    robot_tune.json       gains (firmware names), plant, scenario, metrics, robustness sweep, config.h expectations
    tuned.h               drop-in for src/control/tuned.h
    serial_commands.txt   the same gains as console commands (kp=..., save)
    sim_log.csv           full simulation log of the current run
    sim_plots.png         plots of that run
    sweep.txt             robustness sweep, human readable
    FLASH.md              step by step instructions (for a human or a Claude Code session)
    apply_tune.py         stdlib-only helper: copies tuned.h into the firmware, checks config.h, optionally flashes
"""
from __future__ import annotations

import csv
import copy
import dataclasses
import json
import os
import re
import shutil
import time
from dataclasses import asdict

from . import core
from .core import DEG, Params, PlantParams, Simulation, get_tune
from .serial_link import FIRMWARE_PARAMS

HERE = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.normpath(os.path.join(HERE, "..", "output"))
SCHEMA = 1

SWEEP_CASES = [("nominal", {}), ("mass +20 %", lambda p: dict(mb=p.mb * 1.2)), ("mass -20 %", lambda p: dict(mb=p.mb * 0.8)),
               ("battery -0.6 V", lambda p: dict(Vbat=p.Vbat - 0.6)), ("battery +0.8 V", lambda p: dict(Vbat=p.Vbat + 0.8)),
               ("vibration x2", dict(vibr=2.0)), ("friction x1.5", lambda p: dict(fric=p.fric * 1.5)),
               ("3 ticks delay", dict(delay=3)), ("gyro bias 0.05", dict(gyroBias=0.05)), ("CoM 45 mm", dict(l=0.045))]


def next_name():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    n = 1
    while os.path.exists(os.path.join(OUTPUT_DIR, f"tune_{n}")):
        n += 1
    return f"tune_{n}"


def safe(name):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", name.strip()) or next_name()


def sweep(ctrl: Params, plant: PlantParams, seed=11, seconds=14):
    rows = []
    for name, ov in SWEEP_CASES:
        o = ov(plant) if callable(ov) else ov
        s = Simulation(copy.deepcopy(ctrl), dataclasses.replace(plant, **o), seed=seed)
        s.scenario = "Standard test (firmware sim)"
        m = s.run_headless(seconds)
        import numpy as np
        t = np.fromiter(s.log["t"], float); yw = np.fromiter(s.log["yaw_true"], float)
        quiet = yw[(t > 1.5) & (t < 5.5)]                      # no yaw command here: must stay still
        yaw_std = float(np.std(quiet)) if len(quiet) else 0.0
        rows.append(dict(case=name, fell=m["fall_time"] is not None, fall_time=m["fall_time"], yaw_chatter_rad_s=yaw_std, rms_tilt_deg=m["rms_tilt"],
                         max_tilt_deg=m["max_tilt"], jitter=m["jitter"], rms_speed_err=m["rms_verr"]))
    return rows


def firmware_values(c: Params):
    """exactly what the firmware console accepts (names from src/settings.h), values in firmware units"""
    return {name: float(getattr(c, attr) * scale) for name, (attr, scale) in FIRMWARE_PARAMS.items()}


def run_figure(log, path):
    from matplotlib.figure import Figure
    import numpy as np
    g = lambda k: np.fromiter(log[k], float, count=len(log[k]))
    t = g("t")
    f = Figure(figsize=(11, 9), dpi=110)
    ax = f.subplots(4, 1, sharex=True)
    if len(t):
        ax[0].plot(t, g("theta_true"), label="true"); ax[0].plot(t, g("theta"), label="Kalman", lw=0.8); ax[0].plot(t, g("thetaRef"), "--", label="lean cmd")
        ax[1].plot(t, g("vref"), "--", label="vRef"); ax[1].plot(t, g("v_true"), label="true"); ax[1].plot(t, g("v"), lw=0.8, label="estimate")
        ax[2].plot(t, g("uL"), label="u left"); ax[2].plot(t, g("uR"), lw=0.8, label="u right")
        ax[3].plot(t, g("yawref"), "--", label="yawRef"); ax[3].plot(t, g("yaw_true"), label="true")
    for a, y in zip(ax, ("tilt [deg]", "speed [m/s]", "motor cmd", "yaw rate [rad/s]")):
        a.set_ylabel(y); a.grid(True, alpha=0.3); a.legend(loc="upper right", fontsize=7, ncol=3)
    ax[3].set_xlabel("time [s]")
    f.tight_layout()
    f.savefig(path)


def export_bundle(sim: Simulation, name=None, notes="", measured=None, with_sweep=True):
    """write the bundle, return its folder. `measured` = optional dict of facts the user measured on the real robot."""
    name = safe(name or next_name())
    out = os.path.join(OUTPUT_DIR, name)
    os.makedirs(out, exist_ok=True)
    c, p = sim.ctrl, sim.pp
    sim.sync_geometry()
    default_plant = asdict(PlantParams())
    changed = {k: v for k, v in asdict(p).items() if v != default_plant[k]}
    rows = sweep(c, p) if with_sweep else []
    m = sim.metrics()
    data = dict(
        schema=SCHEMA, name=name, created=time.strftime("%Y-%m-%d %H:%M:%S"), notes=notes,
        generator="sim/balancesim (Simulink - Self Balancing Robot PID Tuning)",
        firmware_params=firmware_values(c),
        firmware_params_note="names/units of src/settings.h: trim and tiltMax in rad; sent with `name=value`, then `save`",
        tuned_h_only=dict(kHead=c.kHead, uLpHz=c.uLpHz, accCompGain=c.accCompGain, note="not settable over serial: only via tuned.h"),
        controller_all=get_tune(c),
        plant=asdict(p),
        plant_changed_from_model_defaults=changed,
        plant_status="edited in the simulator; NOT yet verified against the real robot" if changed else
                     "model defaults from CHASSIS.md / FINAL-PLAN.md; NOT measured on the real robot",
        measured_on_real_robot=measured or {},
        config_h_expectations=dict(GEAR_RATIO=p.N, WHEEL_RADIUS_M=p.r, TRACK_M=p.track, VBAT_NOMINAL=p.Vbat,
                                   MOTOR_DEADZONE=p.dead, CONTROL_HZ=int(round(1 / sim.DT))),
        simulation=dict(scenario=sim.scenario, control_dt=sim.DT, physics_substeps=sim.SUB, noise_seed=sim.seed,
                        actuator_delay_ticks=p.delay, run_time_s=sim.t, log_samples=len(sim.log["t"]),
                        standard_test="vRef +0.3 m/s 6-10 s, -0.2 m/s 14-17 s, push 3 s, yaw 1.0 rad/s 18-20 s"),
        metrics=dict(rms_tilt_deg=m["rms_tilt"], max_tilt_deg=m["max_tilt"], command_jitter=m["jitter"], u_rms=m["u_rms"],
                     rms_speed_err_mps=m["rms_verr"], fall_time_s=m["fall_time"], samples=m["samples"]),
        robustness_sweep=rows,
        files=["tuned.h", "serial_commands.txt", "sim_log.csv", "sim_plots.png", "sweep.txt", "FLASH.md", "apply_tune.py"],
    )
    with open(os.path.join(out, "robot_tune.json"), "w") as f:
        json.dump(data, f, indent=2)
    with open(os.path.join(out, "tuned.h"), "w") as f:
        f.write(core.export_tuned_header(c))
    with open(os.path.join(out, "serial_commands.txt"), "w") as f:
        f.write("# type these in the robot's serial console (115200 baud), one per line\n")
        for k, v in data["firmware_params"].items():
            f.write(f"{k}={v:.5f}\n")
        f.write("save\nget\n")
    L = sim.log
    keys = list(L)
    with open(os.path.join(out, "sim_log.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for row in zip(*[L[k] for k in keys]):
            w.writerow([f"{x:.6g}" for x in row])
    try:
        run_figure(L, os.path.join(out, "sim_plots.png"))
    except Exception as e:                                   # plots are a convenience only
        data["plot_error"] = str(e)
    with open(os.path.join(out, "sweep.txt"), "w") as f:
        f.write(f"{'case':16s} {'result':6s} {'rmsTilt':>8s} {'maxTilt':>8s} {'jitter':>7s} {'vErr':>6s} {'yawNoise':>9s}\n")
        for r in rows:
            f.write(f"{r['case']:16s} {'FELL' if r['fell'] else 'ok':6s} {r['rms_tilt_deg']:8.2f} {r['max_tilt_deg']:8.2f} {r['jitter']:7.3f} {r['rms_speed_err']:6.3f} {r['yaw_chatter_rad_s']:9.3f}{'  <-- YAW UNSTABLE' if r['yaw_chatter_rad_s'] > 0.3 else ''}\n")
    with open(os.path.join(out, "FLASH.md"), "w") as f:
        f.write(FLASH_MD.format(name=name, created=data["created"], plant_status=data["plant_status"],
                                n=p.N, vbat=p.Vbat, dead=p.dead))
    shutil.copyfile(os.path.join(HERE, "apply_tune_template.py"), os.path.join(out, "apply_tune.py"))
    return out


FLASH_MD = """# Flash bundle `{name}`  ({created})

Generated by the PID tuning simulator. **Plant status: {plant_status}.**
`robot_tune.json` is the source of truth; the other files are derived from it.

## What is in here
| file | use |
|---|---|
| `robot_tune.json` | gains in firmware names/units, plant model, scenario, metrics, robustness sweep, expected `config.h` values |
| `tuned.h` | drop-in replacement for `src/control/tuned.h` |
| `serial_commands.txt` | the same gains as console commands (live tuning, no re-flash) |
| `sim_log.csv`, `sim_plots.png` | simulated run, to compare with the real robot's `plot` stream |
| `sweep.txt` | how the tune behaves when the plant is wrong |

## How to apply (Claude Code session in /FP)
1. `python3 sim/output/{name}/apply_tune.py` — copies `tuned.h` to `src/control/tuned.h` (keeps a `.bak`) and checks `src/config.h` against the
   JSON (`GEAR_RATIO`={n:g}, `VBAT_NOMINAL`={vbat:g}, `MOTOR_DEADZONE`={dead:g}). **Fix any mismatch it reports before flashing.**
2. `pio run -e balance -t upload` (add `--flash` to step 1 to do this too). The robot must be off its motor battery / buck while USB is plugged in.
3. **Flash overrides tuned.h!** The firmware loads `tuned.h` and THEN the values saved in the ESP32's flash (NVS). Old saved gains beat the new `tuned.h`.
   Send `reset` on the serial console (or `pio run -t erase` before uploading) and power-cycle, then `get` and compare with `serial_commands.txt`.
   Alternative without re-flashing: paste `serial_commands.txt` into the console (ends with `save`).
4. Hold the robot upright, `arm`. Fine-tune with the live sliders (FINAL-PLAN section 4.5), then record the final values back into the simulator.

## Matching the simulation to the real robot
Everything in `plant` and `config_h_expectations` is a **model value**, not a measurement, unless `measured_on_real_robot` says otherwise.
Measure and update: total mass, CoM height above the axle, gear ratio, `kBemf` (from `motor_test`: 1 / no-load wheel speed at full PWM), dead zone, battery voltage.
Use the firmware `plot` stream (tilt, lean_cmd, speed*10, motor*10 at 50 Hz) for the same test as `sim_log.csv` and compare.
"""
