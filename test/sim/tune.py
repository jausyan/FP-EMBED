#!/usr/bin/env python3
"""Automatic PID tuning in the simulator (Nelder-Mead on a robustness cost).
Build first:  g++ -O2 -std=c++17 -I../../src/control sim.cpp -o sim
Run:          python3 tune.py            -> prints the best gains (copy them into src/control/tuned.h)
Cost = tilt error + control jitter (smoothness) + speed/yaw tracking error, summed over several noise seeds and
plant variations (mass, battery voltage, vibration, friction); a fall costs 1000."""
import subprocess, sys, os, math
import numpy as np
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.environ.get("SIM", os.path.join(HERE, "sim"))

VARIANTS = [  # (seed, plant overrides)
    (1, []),
    (2, ["plant.vibr=2", "plant.Vbat=8.2"]),
    (3, ["plant.mb=0.46", "plant.l=0.04", "plant.Vbat=6.8"]),
    (4, ["plant.mb=0.33", "plant.l=0.032", "plant.fric=0.08", "plant.dead=0.14"]),
    (5, ["plant.vibr=1.5", "plant.gyroBias=0.04"]),
]


EXTRA = os.environ.get("SIM_EXTRA", "").split()


def run(gains, extra=()):
    out = []
    for seed, ov in VARIANTS:
        args = [SIM, f"seed={seed}"] + [f"{k}={v:.6g}" for k, v in gains.items()] + list(ov) + EXTRA + list(extra)
        r = subprocess.run(args, capture_output=True, text=True).stdout.split()
        out.append({kv.split("=")[0]: float(kv.split("=")[1]) for kv in r})
    return out


def cost(gains, w_yaw=0.0):
    c = 0.0
    for m in run(gains):
        if m["fell"] > 0:
            c += 1000.0
            continue
        c += (m["rmsTheta"] + 60 * m["jitter"] + 12 * m["rmsVerr"] + 0.15 * m["maxThetaPush"]
              + 0.2 * m["uRms"] + 4 * m["xErr"] + w_yaw * m["rmsYawErr"])
    return c / len(VARIANTS)


def tune(names, x0, fixed, w_yaw=0.0, iters=250):
    def f(lx):
        g = dict(fixed)
        g.update({n: math.exp(v) for n, v in zip(names, lx)})
        return cost(g, w_yaw)
    res = minimize(f, np.log(x0), method="Nelder-Mead", options={"maxfev": iters, "xatol": 1e-2, "fatol": 1e-3})
    g = dict(fixed)
    g.update({n: math.exp(v) for n, v in zip(names, res.x)})
    return g, res.fun


if __name__ == "__main__":
    g, c = tune(["kp", "kd", "kvp", "kvi", "kBemf"], [float(os.environ.get('KP0', 10)), 0.2, 0.35, 0.1, float(os.environ.get('KB0', 0.058))], {}, iters=500)
    print("balance + speed loops:", {k: round(v, 4) for k, v in g.items()}, "cost", round(c, 3))
    g2, c2 = tune(["kyp", "kyi"], [0.3, 0.3], g, w_yaw=6.0, iters=80)
    print("yaw loop:", {k: round(v, 4) for k, v in g2.items()}, "cost", round(c2, 3))
    for m in run(g2):
        print(m)
