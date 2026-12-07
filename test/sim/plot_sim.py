#!/usr/bin/env python3
"""Plot a CSV written by `./sim --csv run.csv`:  python3 plot_sim.py run.csv out.png"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
out = sys.argv[2] if len(sys.argv) > 2 else "sim.png"
fig, ax = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
ax[0].plot(d["t"], d["theta_true_deg"], label="true tilt", lw=1.2)
ax[0].plot(d["t"], d["theta_deg"], label="estimated (Kalman)", lw=0.8, alpha=0.8)
ax[0].plot(d["t"], d["thetaref_deg"], label="lean command from speed loop", lw=0.8, ls="--")
ax[0].set_ylabel("tilt [deg]"); ax[0].legend(loc="upper right", fontsize=8)
ax[1].plot(d["t"], d["v_true"], label="true speed", lw=1.2)
ax[1].plot(d["t"], d["v"], label="fused estimate (encoders + gyro)", lw=0.8)
ax[1].plot(d["t"], d["vref"], label="command", ls="--", lw=0.8)
ax[1].set_ylabel("speed [m/s]"); ax[1].legend(loc="upper right", fontsize=8)
ax[2].plot(d["t"], d["u"], lw=0.8); ax[2].set_ylabel("motor command u")
ax[3].plot(d["t"], np.degrees(d["yaw_true"]), label="yaw (true)")
ax[3].plot(d["t"], np.degrees(d["heading"]), label="heading from encoders", lw=0.8)
ax[3].set_ylabel("heading [deg]"); ax[3].set_xlabel("time [s]"); ax[3].legend(loc="upper right", fontsize=8)
for a in ax:
    a.grid(alpha=0.3)
plt.tight_layout(); plt.savefig(out, dpi=110)
