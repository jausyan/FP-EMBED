"""Matplotlib live plots embedded in Qt."""
from __future__ import annotations

from itertools import islice

import matplotlib
matplotlib.use("Qt5Agg")
import numpy as np
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
from matplotlib.figure import Figure

BG, FG, GRID = "#1a1c20", "#cfd3da", "#33383f"
C_TRUE, C_EST, C_REF, C_L, C_R, C_GRAY = "#4c9be8", "#f0a030", "#5cc28a", "#e8604c", "#b07ce8", "#8a909a"

CH4 = ["Yaw rate [rad/s]", "Position x [m] / heading [rad]", "Gyro bias estimate [deg/s]", "Tilt rate [deg/s]"]


def tail(d, n):
    n = min(n, len(d))
    if n == 0:
        return np.zeros(0)
    return np.fromiter(islice(reversed(d), n), float, count=n)[::-1]


class PlotPanel(FigureCanvasQTAgg):
    def __init__(self, parent=None):
        self.fig = Figure(figsize=(6, 7), facecolor=BG)
        super().__init__(self.fig)
        self.setParent(parent)
        self.window_s = 10.0
        self.ch4 = 0
        self.ref = None          # pinned reference run (dict of arrays) for A/B comparison
        self.axes = self.fig.subplots(4, 1, sharex=True)
        self.fig.subplots_adjust(left=0.1, right=0.98, top=0.985, bottom=0.06, hspace=0.12)
        for ax in self.axes:
            ax.set_facecolor(BG)
            ax.tick_params(colors=FG, labelsize=8)
            ax.grid(True, color=GRID, lw=0.6)
            for s in ax.spines.values():
                s.set_color(GRID)
        a0, a1, a2, a3 = self.axes
        a0.set_ylabel("Tilt [deg]", color=FG, fontsize=9)
        a1.set_ylabel("Speed [m/s]", color=FG, fontsize=9)
        a2.set_ylabel("Motor cmd u", color=FG, fontsize=9)
        a3.set_xlabel("time [s]", color=FG, fontsize=9)
        mk = lambda ax, c, lbl, **kw: ax.plot([], [], color=c, label=lbl, lw=kw.pop("lw", 1.3), **kw)[0]
        self.l_theta_true = mk(a0, C_TRUE, "true")
        self.l_theta_est = mk(a0, C_EST, "estimate (Kalman)", lw=1.0)
        self.l_theta_ref = mk(a0, C_REF, "θref (lean cmd)", ls="--")
        self.l_v_ref = mk(a1, C_REF, "vRef", ls="--")
        self.l_v_true = mk(a1, C_TRUE, "true")
        self.l_v_est = mk(a1, C_EST, "estimate", lw=1.0)
        self.l_uL = mk(a2, C_L, "u left")
        self.l_uR = mk(a2, C_R, "u right", lw=1.0)
        self.l_4a = mk(a3, C_REF, "", ls="--")
        self.l_4b = mk(a3, C_TRUE, "")
        self.l_4c = mk(a3, C_EST, "", lw=1.0)
        self.r_theta = mk(a0, C_GRAY, "pinned ref", ls=":", lw=1.1)
        self.r_v = mk(a1, C_GRAY, "pinned ref", ls=":", lw=1.1)
        self.r_u = mk(a2, C_GRAY, "pinned ref", ls=":", lw=1.1)
        for ax in (a0, a1, a2):
            leg = ax.legend(loc="upper left", fontsize=7, ncol=4, facecolor=BG, edgecolor=GRID, labelcolor=FG, framealpha=0.8)
        a2.axhline(1, color=GRID, lw=0.8); a2.axhline(-1, color=GRID, lw=0.8)
        self.set_ch4(0)

    def set_ch4(self, i):
        self.ch4 = i
        a3 = self.axes[3]
        a3.set_ylabel(CH4[i], color=FG, fontsize=9)
        old = a3.get_legend()
        if old:
            old.remove()
        names = {0: ("yawRef", "true", ""), 1: ("x", "heading (enc)", ""), 2: ("", "bias", ""), 3: ("", "true", "estimate")}[i]
        for ln, nm in zip((self.l_4a, self.l_4b, self.l_4c), names):
            ln.set_label(nm or "_nolegend_")
        a3.legend(loc="upper left", fontsize=7, ncol=3, facecolor=BG, edgecolor=GRID, labelcolor=FG, framealpha=0.8)

    def pin_reference(self, log):
        n = len(log["t"])
        self.ref = {k: np.fromiter(log[k], float, count=n) for k in ("t", "theta_true", "v_true", "uL")} if n else None

    def clear_reference(self):
        self.ref = None

    @staticmethod
    def _lim(ax, arrs, min_span, pad=0.1):
        v = np.concatenate([a for a in arrs if len(a)]) if any(len(a) for a in arrs) else np.zeros(1)
        lo, hi = float(np.min(v)), float(np.max(v))
        if hi - lo < min_span:
            mid = 0.5 * (hi + lo)
            lo, hi = mid - min_span / 2, mid + min_span / 2
        p = (hi - lo) * pad
        ax.set_ylim(lo - p, hi + p * 3)         # extra headroom for the legend

    def refresh(self, sim):
        L = sim.log
        n = int(self.window_s / sim.DT)
        t = tail(L["t"], n)
        if len(t) < 2:
            return
        g = lambda k: tail(L[k], n)
        th_t, th_e, th_r = g("theta_true"), g("theta"), g("thetaRef")
        v_r, v_t, v_e = g("vref"), g("v_true"), g("v")
        uL, uR = g("uL"), g("uR")
        self.l_theta_true.set_data(t, th_t); self.l_theta_est.set_data(t, th_e); self.l_theta_ref.set_data(t, th_r)
        self.l_v_ref.set_data(t, v_r); self.l_v_true.set_data(t, v_t); self.l_v_est.set_data(t, v_e)
        self.l_uL.set_data(t, uL); self.l_uR.set_data(t, uR)
        i = self.ch4
        if i == 0:
            a, b, c = g("yawref"), g("yaw_true"), np.zeros(0)
        elif i == 1:
            a, b, c = g("x"), g("heading"), np.zeros(0)
        elif i == 2:
            a, b, c = np.zeros(0), g("bias"), np.zeros(0)
        else:
            a, b, c = np.zeros(0), g("omega"), np.zeros(0)
            c = np.gradient(th_t, t) if len(t) > 2 else np.zeros(0)
            b, c = c, b
        for ln, arr in ((self.l_4a, a), (self.l_4b, b), (self.l_4c, c)):
            ln.set_data(t[-len(arr):] if len(arr) else [], arr)
        t0 = max(t[-1] - self.window_s, 0.0)
        t1 = max(t[-1], self.window_s)
        r = self.ref
        sel = lambda k: (r["t"][(r["t"] >= t0) & (r["t"] <= t1)], r[k][(r["t"] >= t0) & (r["t"] <= t1)]) if r else ([], [])
        self.r_theta.set_data(*sel("theta_true")); self.r_v.set_data(*sel("v_true")); self.r_u.set_data(*sel("uL"))
        a0, a1, a2, a3 = self.axes
        a0.set_xlim(t0, t1)
        self._lim(a0, [th_t, th_e, th_r], 4.0)
        self._lim(a1, [v_r, v_t, v_e], 0.3)
        a2.set_ylim(-1.15, 1.45)
        self._lim(a3, [a, b, c], 0.5)
        self.draw_idle()
