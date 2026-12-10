"""Automatic PID tuning: Nelder-Mead on a robustness cost, evaluated on several plant variations in parallel.

Same idea as test/sim/tune.py, but it runs the Python simulator (so it uses whatever the Robot tab says) and needs no scipy.
Cost per plant = tilt RMS + 60*command jitter + 40*speed error + 0.15*tilt peak after the push + 0.2*motor effort
                 + 10*position error (+ yaw error in the yaw stage); a fall costs 1000 minus a credit for the time it survived.

CLI:  python -m balancesim.autotune [--vbat 7.4] [--evals 350] [--save NAME]
"""
from __future__ import annotations

import argparse
import copy
import dataclasses
import math
import multiprocessing as mp
import os
import sys

import numpy as np

from .core import Params, PlantParams, Simulation, get_tune, set_tune

T_END = 14.0
# sane ranges for a real robot (kBemf: physical value is about 0.06, firmware default 0.097; much higher = over-compensation)
BOUNDS = dict(kp=(3.0, 20.0), kd=(0.05, 1.0), kvp=(0.15, 1.5), kvi=(0.03, 0.5), kBemf=(0.04, 0.12), kyp=(0.02, 1.5), kyi=(0.02, 3.0))


def variants(base: PlantParams):
    """(seed, plant) pairs: nominal + mass / battery / vibration / friction / bias spread (from tune.py)"""
    r = dataclasses.replace
    vb = base.Vbat
    return [
        (1, r(base), {}),
        (2, r(base, vibr=base.vibr * 2, Vbat=vb * 1.1), {}),
        (3, r(base, mb=base.mb * 1.2, l=base.l * 1.12, Vbat=max(vb * 0.95, 5.5)), {}),
        (4, r(base, mb=base.mb * 0.86, l=base.l * 0.9, fric=base.fric * 1.6, dead=0.14), {}),
        (5, r(base, vibr=base.vibr * 1.5, gyroBias=0.04, delay=base.delay + 1), {}),
        # gain-margin cases: the real motor / gearbox will not match the model, so the tune must survive wrong gains
        (6, r(base), dict(kp=0.6)),
        (7, r(base), dict(kp=1.5, kBemf=0.7)),
        (8, r(base, delay=base.delay + 2), dict(kd=0.7)),
    ]


def evaluate(args):
    """one plant: returns cost (module level so it can run in a process pool)"""
    ctrl, plant, seed, w_yaw, scale = args
    ctrl = copy.deepcopy(ctrl)
    for k, f in scale.items():
        setattr(ctrl, k, getattr(ctrl, k) * f)
    s = Simulation(ctrl, plant, seed=seed)
    if w_yaw:
        return evaluate_yaw(s, w_yaw)
    s.scenario = "Standard test (firmware sim)"
    for _ in range(int(T_END / s.DT)):
        s.tick()
        if abs(s.plant.th) > 0.7:
            break
    m = s.metrics()
    if m["fall_time"] is not None or s.t < T_END - 0.1:
        return 1000.0 - 40.0 * (m["fall_time"] or s.t)
    L = s.log
    t = np.fromiter(L["t"], float)
    th = np.fromiter(L["theta_true"], float)
    push = th[(t > 3.0) & (t < 4.5)]
    vr = np.fromiter(L["vref"], float)
    xerr = abs(s.plant.x - float(np.sum(vr)) * s.DT)       # distance driven vs the commanded path (integral of vRef)
    yerr = 0.0
    if w_yaw:
        yt = np.fromiter(L["yaw_true"], float)
        yr = np.fromiter(L["yawref"], float)
        yerr = float(np.sqrt(np.mean(((yt - yr)[(t > 18)]) ** 2))) if (t > 18).any() else 0.0
    return (m["rms_tilt"] + 60 * m["jitter"] + 40 * m["rms_verr"] + 0.15 * float(np.max(np.abs(push)) if len(push) else 0)
            + 0.2 * m["u_rms"] + 10 * xerr + w_yaw * yerr)


def evaluate_yaw(s, w_yaw):
    """yaw stage: turn steps (+-1.5 rad/s) then drive straight at 0.2 m/s; penalises yaw error, chatter and command jitter"""
    s.scenario = "Manual"
    T = 14.0
    for i in range(int(T / s.DT)):
        t = s.t
        s.manual_yaw = 1.5 if 3 <= t < 5 else (-1.5 if 7 <= t < 9 else 0.0)
        s.manual_v = 0.2 if t >= 10 else 0.0
        s.tick()
        if abs(s.plant.th) > 0.7:
            break
    m = s.metrics()
    if m["fall_time"] is not None or s.t < T - 0.1:
        return 1000.0 - 40.0 * (m["fall_time"] or s.t)
    L = s.log
    t = np.fromiter(L["t"], float)
    yt, yr = np.fromiter(L["yaw_true"], float), np.fromiter(L["yawref"], float)
    yerr = float(np.sqrt(np.mean((yt - yr)[t > 1.5] ** 2)))
    straight = yt[(t > 11) | ((t > 1.5) & (t < 2.8))]            # no yaw command: must stay quiet
    chatter = float(np.std(straight)) if len(straight) else 0.0
    return m["rms_tilt"] + 60 * m["jitter"] + w_yaw * yerr + 20 * chatter


def nelder_mead(f, x0, step=0.25, max_evals=300, tol=1e-3, progress=None, stop=lambda: False):
    n = len(x0)
    pts = [np.array(x0, float)] + [np.array(x0, float) + step * np.eye(n)[i] for i in range(n)]
    vals = [f(p) for p in pts]
    ne = n + 1
    while ne < max_evals and not stop():
        o = np.argsort(vals)
        pts, vals = [pts[i] for i in o], [vals[i] for i in o]
        if abs(vals[-1] - vals[0]) < tol and np.max([np.abs(p - pts[0]).max() for p in pts]) < 5e-3:
            break
        c = np.mean(pts[:-1], axis=0)
        xr = c + (c - pts[-1]); fr = f(xr); ne += 1
        if fr < vals[0]:
            xe = c + 2 * (c - pts[-1]); fe = f(xe); ne += 1
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = c + 0.5 * ((xr if fr < vals[-1] else pts[-1]) - c); fc = f(xc); ne += 1
            if fc < min(fr, vals[-1]):
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, n + 1):
                    pts[i] = pts[0] + 0.5 * (pts[i] - pts[0]); vals[i] = f(pts[i]); ne += 1
        if progress:
            progress(ne, min(vals))
    i = int(np.argmin(vals))
    return pts[i], vals[i], ne


def autotune(ctrl: Params, plant: PlantParams, evals=350, progress=None, stop=lambda: False, workers=None, yaw_only=False, fix_bemf=False):
    """returns (tuned Params, cost_before, cost_after)"""
    workers = workers or max(1, min(8, os.cpu_count() or 1))
    var = variants(plant)
    pool = mp.get_context("fork").Pool(workers) if workers > 1 else None
    mapper = pool.map if pool else map

    yaw_var = [(1, plant, {}), (2, dataclasses.replace(plant, Vbat=plant.Vbat * 1.14), {}),      # full pack: more torque per command
               (3, plant, dict(kyp=1.6, kyi=1.6)), (4, plant, dict(kyp=0.5, kyi=0.5)),            # gain margin both ways
               (5, dataclasses.replace(plant, delay=plant.delay + 2, vibr=plant.vibr * 2), {})]

    def cost(p: Params, w_yaw=0.0):
        v = yaw_var if w_yaw else var
        costs = list(mapper(evaluate, [(p, pl, sd, w_yaw, sc) for sd, pl, sc in v]))
        return float(np.mean(costs))

    try:
        base = copy.deepcopy(ctrl)
        c0 = cost(base)
        names = ["kp", "kd", "kvp", "kvi"] + ([] if fix_bemf else ["kBemf"])   # fix_bemf: keep the measured value

        def mk(x, names, p0):
            p = copy.deepcopy(p0)
            for n, v in zip(names, x):
                lo, hi = BOUNDS[n]
                if n == "kBemf":                                  # physical value is proportional to 1 / battery voltage
                    lo, hi = lo * 7.4 / plant.Vbat, hi * 7.4 / plant.Vbat
                setattr(p, n, min(max(math.exp(v), lo), hi))
            return p

        x0 = [math.log(max(getattr(base, n), 1e-4)) for n in names]
        n1 = 0 if yaw_only else int(evals * 0.75)
        if yaw_only:
            best, x = copy.deepcopy(base), None
        else:
          x, c1, _ = nelder_mead(lambda v: cost(mk(v, names, base)), x0, max_evals=n1,
                               progress=(lambda e, c: progress(e, evals, c, "balance + speed loops")) if progress else None, stop=stop)
        if x is not None:
            best = mk(x, names, base)
        if not stop():
            ny = ["kyp", "kyi"]
            y0 = [math.log(max(getattr(best, n), 1e-3)) for n in ny]
            y, c2, _ = nelder_mead(lambda v: cost(mk(v, ny, best), 6.0), y0, max_evals=evals - n1,
                                   progress=(lambda e, c: progress(n1 + e, evals, c, "yaw loop")) if progress else None, stop=stop)
            best = mk(y, ny, best)
        return best, c0, cost(best)
    finally:
        if pool:
            pool.close()


def report(ctrl, plant, label):
    out = [f"{label}"]
    for name, sc in (("kp x0.6", dict(kp=0.6)), ("kp x1.5", dict(kp=1.5)), ("kd x0.6", dict(kd=0.6)), ("kBemf x0.7", dict(kBemf=0.7))):
        c2 = copy.deepcopy(ctrl)
        for k, f in sc.items():
            setattr(c2, k, getattr(c2, k) * f)
        m = Simulation(c2, plant, seed=11).run_headless(14)
        out.append(f"  {name:16s} {'FELL' if m['fall_time'] is not None else 'ok  '}  rmsTilt {m['rms_tilt']:.2f}  max {m['max_tilt']:.1f}  jitter {m['jitter']:.3f}  vErr {m['rms_verr']:.3f}")
    for name, ov in (("nominal", {}), ("mass +20 %", dict(mb=plant.mb * 1.2)), ("mass -20 %", dict(mb=plant.mb * 0.8)),
                     ("battery 7.0 V", dict(Vbat=7.0)), ("vibration x2", dict(vibr=2.0)), ("friction x1.5", dict(fric=plant.fric * 1.5)),
                     ("3 ticks delay", dict(delay=3)), ("gyro bias 0.05", dict(gyroBias=0.05)), ("tall CoM 45 mm", dict(l=0.045))):
        s = Simulation(copy.deepcopy(ctrl), dataclasses.replace(plant, **ov), seed=11)
        m = s.run_headless(14)
        out.append(f"  {name:16s} {'FELL' if m['fall_time'] is not None else 'ok  '}  rmsTilt {m['rms_tilt']:.2f}  max {m['max_tilt']:.1f}  jitter {m['jitter']:.3f}  vErr {m['rms_verr']:.3f}")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vbat", type=float, default=None)
    ap.add_argument("--evals", type=int, default=350)
    ap.add_argument("--yaw-only", action="store_true", help="tune only kyp/kyi (starts from --kyp/--kyi)")
    ap.add_argument("--load", default=None, help="start from this saved profile")
    ap.add_argument("--kyp", type=float, default=None)
    ap.add_argument("--kyi", type=float, default=None)
    ap.add_argument("--dead", type=float, default=None, help="controller dead-zone compensation (motor_test value)")
    ap.add_argument("--fix-bemf", type=float, default=None, help="measured kBemf (1 / no-load wheel speed in rad/s): kept fixed, not tuned")
    ap.add_argument("--vdrop", type=float, default=None)
    ap.add_argument("--delay", type=int, default=None)
    ap.add_argument("--save", default="best_auto")
    a = ap.parse_args()
    from . import profiles
    c, p = Params(), PlantParams()
    if a.load:
        profiles.apply_profile(profiles.load_profile(a.load), c, p)
    if a.kyp:
        c.kyp = a.kyp
    if a.kyi:
        c.kyi = a.kyi
    if a.vbat:
        p.Vbat = a.vbat
        c.kBemf *= 7.4 / a.vbat if not a.load else 1.0                                   # start from the voltage-scaled feed-forward
    if a.dead is not None:
        p.dead = a.dead
    if a.vdrop is not None:
        p.Vdrop = a.vdrop
    if a.delay is not None:
        p.delay = a.delay
    if a.fix_bemf is not None:
        c.kBemf = a.fix_bemf
    last = {"n": 0}

    def prog(e, tot, cost, stage):
        if e - last["n"] >= 25:
            last["n"] = e
            print(f"  {stage}: {e}/{tot} evals, best cost {cost:.3f}", flush=True)

    best, c0, c1 = autotune(c, p, a.evals, prog, yaw_only=a.yaw_only, fix_bemf=a.fix_bemf is not None)
    print(report(c, p, "BEFORE (firmware defaults)"))
    print(report(best, p, "AFTER (auto-tuned)"))
    print(f"\ncost {c0:.3f} -> {c1:.3f}")
    print({k: round(v, 4) for k, v in get_tune(best).items()})
    profiles.save_profile(a.save, best, p, "auto-tuned by balancesim.autotune", {"cost": c1})


if __name__ == "__main__":
    main()


# ============================================================================ stillness tuning
def evaluate_still(args):
    """standing-still quality on one plant (module level for the process pool). Also keeps the standard test healthy."""
    ctrl, plant, seed, w_still, _ = args
    s = Simulation(copy.deepcopy(ctrl), plant, seed=seed)
    s.scenario = "Hold still"
    for _ in range(int(20 / s.DT)):
        s.tick()
        if abs(s.plant.th) > 0.7:
            return 1000.0
    L = s.log
    t = np.fromiter(L["t"], float)
    m = t > 6
    x = np.fromiter(L["x"], float)[m]
    th = np.fromiter(L["theta_true"], float)[m]
    wander = (x.max() - x.min()) * 100                      # cm peak to peak
    jit = s.metrics()["jitter"]
    c2 = Simulation(copy.deepcopy(ctrl), plant, seed=seed)  # driving must not get worse
    c2.scenario = "Standard test (firmware sim)"
    drive = c2.run_headless(14)
    if drive["fall_time"] is not None:
        return 1000.0
    return wander + 30 * float(np.std(th)) + 100 * jit + 12 * drive["rms_tilt"] + 60 * drive["rms_verr"]


def autotune_still(ctrl: Params, plant: PlantParams, evals=300, progress=None, stop=lambda: False, workers=None):
    """tune kp kd kvp kvi for the smallest wander when standing; plant friction is varied because the real dead zone is uncertain"""
    workers = workers or max(1, min(8, os.cpu_count() or 1))
    r = dataclasses.replace
    var = [(1, r(plant), {}), (2, r(plant, fric=plant.fric * 0.6), {}), (3, r(plant, fric=plant.fric * 1.4), {}),
           (4, r(plant, vibr=plant.vibr * 2), {}), (5, r(plant, mb=plant.mb * 1.2, l=plant.l * 1.1), {}), (6, r(plant, delay=plant.delay + 2), {})]
    pool = mp.get_context("fork").Pool(workers)
    names = ["kp", "kd", "kvp", "kvi"]

    def mk(x):
        p = copy.deepcopy(ctrl)
        for n, v in zip(names, x):
            lo, hi = BOUNDS[n]
            setattr(p, n, min(max(math.exp(v), lo), hi))
        return p

    def cost(p):
        return float(np.mean(pool.map(evaluate_still, [(p, pl, sd, 1.0, sc) for sd, pl, sc in var])))

    try:
        c0 = cost(ctrl)
        x, c1, _ = nelder_mead(lambda v: cost(mk(v)), [math.log(getattr(ctrl, n)) for n in names], step=0.2, max_evals=evals,
                               progress=(lambda e, c: progress(e, evals, c, "stillness")) if progress else None, stop=stop)
        return mk(x), c0, c1
    finally:
        pool.close()
