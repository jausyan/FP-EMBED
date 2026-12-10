"""Python port of the firmware controller (src/control/*.h) and of the plant in test/sim/sim.cpp.

Everything here is GUI-free so it can also be used from scripts / tests.
Sign conventions follow the firmware: theta > 0 = leaning FORWARD, yaw > 0 = turning LEFT.
"""
from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field, fields, asdict

PI = math.pi
DEG = PI / 180.0
G = 9.80665


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


# ============================================================================ filters / PID
class LowPass:
    def __init__(self):
        self.a, self.y, self.primed = 1.0, 0.0, False

    def set_cutoff(self, fc, dt):
        if fc <= 0:
            self.a = 1.0
            return
        rc = 1.0 / (2 * PI * fc)
        self.a = dt / (rc + dt)

    def update(self, x):
        if not self.primed:
            self.y, self.primed = x, True
        self.y += self.a * (x - self.y)
        return self.y

    def reset(self, v=0.0):
        self.y, self.primed = v, True


class SlewLimiter:
    def __init__(self):
        self.y = 0.0

    def update(self, x, max_rate, dt):
        d = max_rate * dt
        self.y += clamp(x - self.y, -d, d)
        return self.y

    def reset(self, v=0.0):
        self.y = v


class PitchKalman:
    def __init__(self):
        self.angle = self.bias = 0.0
        self.P00 = self.P11 = 0.1
        self.P01 = self.P10 = 0.0
        self.qAngle, self.qBias, self.rAcc = 2e-5, 1e-7, 3e-3
        self.gateG, self.rejectG = 0.05, 0.5
        self.primed = False

    def update(self, gyro, acc_angle, acc_norm, dt):
        if not self.primed:
            self.angle, self.primed = acc_angle, True
        self.angle += (gyro - self.bias) * dt
        self.P00 += dt * (dt * self.P11 - self.P01 - self.P10 + self.qAngle)
        self.P01 -= dt * self.P11
        self.P10 -= dt * self.P11
        self.P11 += self.qBias * dt
        dev = abs(acc_norm - 1.0)
        if dev < self.rejectG:
            x = dev / self.gateG
            R = self.rAcc * (1 + x * x)
            S = self.P00 + R
            K0, K1 = self.P00 / S, self.P10 / S
            y = acc_angle - self.angle
            self.angle += K0 * y
            self.bias += K1 * y
            p00, p01 = self.P00, self.P01
            self.P00 -= K0 * p00
            self.P01 -= K0 * p01
            self.P10 -= K1 * p00
            self.P11 -= K1 * p01
        return self.angle


class PID:
    def __init__(self):
        self.kp = self.ki = self.kd = 0.0
        self.out_min, self.out_max = -1.0, 1.0
        self.i_min, self.i_max = -1.0, 1.0
        self.i = 0.0

    def update(self, err, dt, rate=0.0):
        un = self.kp * err + self.i - self.kd * rate
        u = clamp(un, self.out_min, self.out_max)
        pushing = (un > self.out_max and err > 0) or (un < self.out_min and err < 0)
        if not pushing:
            self.i += self.ki * err * dt
        self.i = clamp(self.i, self.i_min, self.i_max)
        return u

    def reset(self):
        self.i = 0.0


def duty_from_command(u, dead, eps=0.04):
    """motor_map.h: command -> PWM duty with the dead zone faded in."""
    a = abs(u)
    if a < 1e-5:
        return 0.0
    a = min(a, 1.0)
    fade = a / eps if a < eps else 1.0
    d = dead * fade + a * (1 - dead)
    return -d if u < 0 else d


# ============================================================================ parameters
@dataclass
class Params:
    """Controller parameters (names identical to struct sbr::Params in balance.h)."""
    # estimator
    qAngle: float = 2e-5
    qBias: float = 1e-7
    rAcc: float = 3e-3
    gyroLpHz: float = 40.0
    speedLpHz: float = 8.0
    accelLpHz: float = 3.0
    accCompGain: float = 1.0
    trimAngle: float = 0.0          # rad
    # angle loop
    kp: float = 9.25
    ki: float = 0.0
    kd: float = 0.22
    # speed loop
    kvp: float = 0.34
    kvi: float = 0.084
    thetaRefMax: float = 10.0 * DEG
    thetaRefSlew: float = 60.0 * DEG
    vRefSlew: float = 0.8
    # yaw
    kyp: float = 0.25
    kyi: float = 0.63
    kHead: float = 3.0
    yawMax: float = 0.5
    # motor
    kBemf: float = 0.097
    uLpHz: float = 0.0
    # safety / start
    tiltCutDeg: float = 35.0
    armDeg: float = 3.0
    armHold: float = 0.5
    rampTime: float = 0.5
    # geometry (set from the plant)
    wheelRadius: float = 0.0325
    track: float = 0.167
    countsPerRev: float = 11 * 4 * 34.0


@dataclass
class PlantParams:
    """Plant (physical robot) parameters, same numbers as PlantParams in sim.cpp."""
    mb: float = 0.427        # body mass above the axle [kg] (3S pack included)
    l: float = 0.0405        # axle -> centre of mass [m]
    Ib: float = 7e-4
    mw: float = 0.06
    Iw: float = 3.2e-5
    r: float = 0.0325
    Jr: float = 6e-7
    N: float = 34.0          # gear ratio
    Kt: float = 0.0127
    Ke: float = 0.0127
    R: float = 6.0
    fric: float = 0.05
    Vbat: float = 11.1
    Vdrop: float = 1.8
    Iz: float = 0.002
    cyaw: float = 0.01
    scrub: float = 0.01
    track: float = 0.167
    hImu: float = 0.06
    gyroNoise: float = 0.004
    gyroBias: float = 0.02
    accNoise: float = 0.015
    vibr: float = 1.0
    dead: float = 0.22       # dead zone used by the controller's motor map
    delay: int = 1           # control ticks of actuator delay
    theta0: float = 2.0      # deg, lean when released
    push: float = 0.4        # rad/s pitch-rate kick of the "push" button


# (key, label, min, max, step, decimals, tooltip) -> used by the GUI to build the sliders
PID_SPECS = [
    ("Angle loop (inner, 200 Hz)  u = kp*(theta-thetaRef) + ki*int + kd*omega", None),
    ("kp", "kp", 0.0, 30.0, 0.05, 2, "output (fraction of battery) per rad of tilt"),
    ("ki", "ki", 0.0, 20.0, 0.05, 2, "integral of the angle loop (normally 0)"),
    ("kd", "kd", 0.0, 1.5, 0.005, 3, "per rad/s of tilt rate (from the gyro)"),
    ("Speed loop (outer)  thetaRef = kvp*(vRef-v) + kvi*int(vRef-v)", None),
    ("kvp", "kvp", 0.0, 2.0, 0.005, 3, "rad of lean per m/s of speed error"),
    ("kvi", "kvi", 0.0, 1.0, 0.002, 3, "rad of lean per metre of position error"),
    ("Yaw loop", None),
    ("kyp", "kyp", 0.0, 2.0, 0.01, 2, "P on gyro-z"),
    ("kyi", "kyi", 0.0, 4.0, 0.01, 2, "I on gyro-z"),
    ("kHead", "kHead", 0.0, 10.0, 0.05, 2, "heading hold gain [rad/s per rad]"),
    ("Feed-forward / trim", None),
    ("kBemf", "kBemf", 0.0, 0.3, 0.001, 3, "back-EMF feed-forward = 1/(no-load wheel speed)"),
    ("trimDeg", "trim [deg]", -5.0, 5.0, 0.05, 2, "mechanical balance point offset"),
    ("Filters", None),
    ("gyroLpHz", "gyro LP [Hz]", 1.0, 100.0, 0.5, 1, "low-pass on the D term"),
    ("speedLpHz", "speed LP [Hz]", 1.0, 50.0, 0.5, 1, "low-pass on the fused ground speed"),
    ("uLpHz", "output LP [Hz]", 0.0, 100.0, 0.5, 1, "optional low-pass on the command (0 = off)"),
    ("vRefSlew", "vRef slew [m/s2]", 0.1, 5.0, 0.05, 2, "speed command ramp"),
]

PID_KEYS = [s[0] for s in PID_SPECS if s[1] is not None]


def get_tune(p: Params) -> dict:
    d = {k: getattr(p, k) for k in PID_KEYS if k != "trimDeg"}
    d["trimDeg"] = p.trimAngle / DEG
    return d


def set_tune(p: Params, d: dict):
    for k, v in d.items():
        if k == "trimDeg":
            p.trimAngle = float(v) * DEG
        elif hasattr(p, k):
            setattr(p, k, float(v))


# ============================================================================ controller
@dataclass
class Input:
    gyroPitch: float = 0.0
    gyroYaw: float = 0.0
    ax: float = 0.0
    az: float = 1.0
    aNorm: float = 1.0
    encL: int = 0
    encR: int = 0


DISARMED, WAIT_UPRIGHT, RUNNING = 0, 1, 2
STATE_NAMES = {DISARMED: "DISARMED", WAIT_UPRIGHT: "ARMING", RUNNING: "RUNNING"}


class BalanceController:
    """Line-by-line port of sbr::BalanceController::step."""

    def __init__(self, p: Params):
        self.p = p
        self.kf = PitchKalman()
        self.dt = 0.005
        self.state = DISARMED
        self.arm_req = False
        self.enc_primed = False
        self.upright = self.ramp = 0.0
        self.theta = self.v = self.a_cart_g = self.heading = self.heading_target = self.pos = 0.0
        self.psiL_p = self.psiR_p = 0.0
        self.v_ref = self.yaw_ref = 0.0
        self.lp_omega, self.lp_v, self.lp_a = LowPass(), LowPass(), LowPass()
        self.lp_wl, self.lp_wr, self.lp_u = LowPass(), LowPass(), LowPass()
        self.theta_ref_s, self.v_slew = SlewLimiter(), SlewLimiter()
        self.pid_angle, self.pid_speed, self.pid_yaw = PID(), PID(), PID()
        self.dbg = dict(theta=0, omega=0, v=0, thetaRef=0, uBal=0, uYaw=0, bias=0, heading=0, pos=0)
        self.configure(self.dt)

    def configure(self, dt=None):
        """call after changing p (also while running)"""
        p = self.p
        if dt is not None:
            self.dt = dt
        dt = self.dt
        kf = self.kf
        kf.qAngle, kf.qBias, kf.rAcc = p.qAngle, p.qBias, p.rAcc
        self.lp_omega.set_cutoff(p.gyroLpHz, dt)
        self.lp_v.set_cutoff(p.speedLpHz, dt)
        self.lp_a.set_cutoff(p.accelLpHz, dt)
        self.lp_wl.set_cutoff(25.0, dt)
        self.lp_wr.set_cutoff(25.0, dt)
        self.lp_u.set_cutoff(p.uLpHz, dt)
        a = self.pid_angle
        a.kp, a.ki, a.kd = p.kp, p.ki, p.kd
        a.out_min, a.out_max, a.i_min, a.i_max = -1.0, 1.0, -0.2, 0.2
        s = self.pid_speed
        s.kp, s.ki, s.kd = p.kvp, p.kvi, 0.0
        s.out_min = s.i_min = -p.thetaRefMax
        s.out_max = s.i_max = p.thetaRefMax
        y = self.pid_yaw
        y.kp, y.ki, y.kd = p.kyp, p.kyi, 0.0
        y.out_min = y.i_min = -p.yawMax
        y.out_max = y.i_max = p.yawMax

    def set_command(self, v_ref, yaw_rate_ref):
        self.v_ref, self.yaw_ref = v_ref, yaw_rate_ref

    def request_arm(self, on):
        self.arm_req = on
        if not on:
            self.state = DISARMED

    def step(self, inp: Input):
        p, dt = self.p, self.dt
        # 1. tilt estimate
        acc_angle = math.atan2(-inp.ax + p.accCompGain * self.a_cart_g, inp.az)
        self.theta = self.kf.update(inp.gyroPitch, acc_angle, inp.aNorm, dt) - p.trimAngle
        omega = inp.gyroPitch - self.kf.bias
        omega_d = self.lp_omega.update(omega)
        # 2. wheels
        rad = 2 * PI / p.countsPerRev
        psiL, psiR = inp.encL * rad, inp.encR * rad
        if not self.enc_primed:
            self.psiL_p, self.psiR_p, self.enc_primed = psiL, psiR, True
        wL, wR = (psiL - self.psiL_p) / dt, (psiR - self.psiR_p) / dt
        self.psiL_p, self.psiR_p = psiL, psiR
        wLf, wRf = self.lp_wl.update(wL), self.lp_wr.update(wR)
        v_raw = p.wheelRadius * (0.5 * (wL + wR) + omega)
        v_prev = self.v
        self.v = self.lp_v.update(v_raw)
        self.a_cart_g = self.lp_a.update((self.v - v_prev) / dt) / G
        self.heading = p.wheelRadius * (psiR - psiL) / p.track
        self.pos = p.wheelRadius * (0.5 * (psiL + psiR) + (self.theta + p.trimAngle))
        # 3. state machine
        tilt_deg = self.theta / DEG
        if self.state != DISARMED and abs(tilt_deg) > p.tiltCutDeg:
            self.state, self.arm_req = DISARMED, False
        if self.arm_req and self.state == DISARMED:
            self.state, self.upright = WAIT_UPRIGHT, 0.0
        if self.state == WAIT_UPRIGHT:
            if abs(tilt_deg) < p.armDeg:
                self.upright += dt
            else:
                self.upright = 0.0
            if self.upright >= p.armHold:
                self.state, self.ramp = RUNNING, 0.0
                self.pid_angle.reset(); self.pid_speed.reset(); self.pid_yaw.reset()
                self.theta_ref_s.reset(0.0); self.v_slew.reset(0.0)
                self.heading_target = self.heading
                self.lp_u.reset(0.0)
        if self.state != RUNNING:
            self.dbg = dict(theta=self.theta, omega=omega, v=self.v, thetaRef=0.0, uBal=0.0, uYaw=0.0,
                            bias=self.kf.bias, heading=self.heading, pos=self.pos)
            return 0.0, 0.0
        self.ramp = clamp(self.ramp + dt / max(p.rampTime, 1e-3), 0.0, 1.0)
        # 4. outer loop
        v_ref = self.v_slew.update(self.v_ref, p.vRefSlew, dt)
        theta_cmd = self.pid_speed.update(v_ref - self.v, dt)
        theta_ref = self.theta_ref_s.update(theta_cmd, p.thetaRefSlew, dt)
        # 5. inner loop (D from gyro)
        u_bal = self.pid_angle.update(self.theta - theta_ref, dt, -omega_d)
        # 6. yaw
        yaw_rate = self.yaw_ref
        if abs(self.yaw_ref) > 0.02:
            self.heading_target = self.heading
        else:
            yaw_rate = clamp(p.kHead * (self.heading_target - self.heading), -1.5, 1.5)
        u_yaw = self.pid_yaw.update(yaw_rate - inp.gyroYaw, dt)
        # 7. mix
        base = self.lp_u.update(u_bal)
        uL = self.ramp * clamp(base - u_yaw + p.kBemf * wLf, -1.0, 1.0)
        uR = self.ramp * clamp(base + u_yaw + p.kBemf * wRf, -1.0, 1.0)
        self.dbg = dict(theta=self.theta, omega=omega, v=self.v, thetaRef=theta_ref, uBal=u_bal, uYaw=u_yaw,
                        bias=self.kf.bias, heading=self.heading, pos=self.pos)
        return uL, uR


# ============================================================================ plant
FALL_ANGLE = 75.0 * DEG       # body lies on the floor beyond this lean


class Plant:
    """Nonlinear two-wheel inverted pendulum + geared DC motors (port of Plant in sim.cpp)."""

    def __init__(self, q: PlantParams):
        self.q = q
        self.x = self.th = self.xd = self.thd = self.yaw = self.yawd = self.xdd = self.thdd = 0.0
        self.px = self.py = 0.0    # world position of the axle centre
        self.fallen = False

    def step(self, uL, uR, h):
        P = self.q
        th, thd, xd, yawd = self.th, self.thd, self.xd, self.yawd
        xv = (xd - 0.5 * P.track * yawd, xd + 0.5 * P.track * yawd)
        u = (uL, uR)
        T = [0.0, 0.0]
        for k in range(2):
            V = u[k] * P.Vbat
            V = math.copysign(max(0.0, abs(V) - P.Vdrop), V)
            wrel = xv[k] / P.r - thd
            i = (V - P.Ke * P.N * wrel) / P.R
            T[k] = P.N * P.Kt * i - P.fric * math.tanh(wrel / 0.05)
        tau = T[0] + T[1]
        J = P.Jr * P.N * P.N
        r2 = P.r * P.r
        M11 = P.mw + P.mb + (P.Iw + J) / r2
        M12 = P.mb * P.l * math.cos(th) - J / P.r
        M22 = P.Ib + P.mb * P.l * P.l + J
        b1 = tau / P.r + P.mb * P.l * thd * thd * math.sin(th)
        b2 = P.mb * G * P.l * math.sin(th) - tau
        det = M11 * M22 - M12 * M12
        self.xdd = (b1 * M22 - M12 * b2) / det
        self.thdd = (M11 * b2 - M12 * b1) / det
        yawdd = ((T[1] - T[0]) / P.r * 0.5 * P.track - P.cyaw * yawd - P.scrub * math.tanh(yawd / 0.1)) / P.Iz
        self.xd += self.xdd * h
        self.thd += self.thdd * h
        self.yawd += yawdd * h
        self.x += self.xd * h
        self.th += self.thd * h
        self.yaw += self.yawd * h
        self.px += self.xd * math.cos(self.yaw) * h
        self.py += self.xd * math.sin(self.yaw) * h
        if abs(self.th) > FALL_ANGLE:           # lying on the floor: stop the pendulum
            self.th = math.copysign(FALL_ANGLE, self.th)
            self.thd = 0.0
            self.fallen = True
            self.xd *= 0.98                     # rolling friction while lying down


# ============================================================================ scenarios
SCENARIOS = ["Manual (keyboard / joystick)", "Hold still", "Standard test (firmware sim)",
             "Speed step 0.3 m/s", "Speed square wave", "Sine speed", "Turn step", "Figure eight",
             "Periodic push"]


def scenario_command(name, t):
    """returns (vRef, yawRef, push) for scenario `name` at time t (seconds since release)"""
    if name == "Standard test (firmware sim)":
        v = 0.3 if 6 <= t < 10 else (-0.2 if 14 <= t < 17 else 0.0)
        y = 1.0 if 18 <= t < 20 else 0.0
        return v, y, 3.0 <= t < 3.0 + 0.005
    if name == "Speed step 0.3 m/s":
        return (0.3 if t >= 2.0 else 0.0), 0.0, False
    if name == "Speed square wave":
        return (0.25 if int(t // 3) % 2 == 1 else -0.25) if t >= 2 else 0.0, 0.0, False
    if name == "Sine speed":
        return (0.3 * math.sin(2 * PI * (t - 2) / 6.0) if t >= 2 else 0.0), 0.0, False
    if name == "Turn step":
        return 0.0, (1.5 if 2 <= t < 4 else (-1.5 if 6 <= t < 8 else 0.0)), False
    if name == "Figure eight":
        if t < 2:
            return 0.0, 0.0, False
        ph = (t - 2) % 12.0
        return 0.25, (1.0 if ph < 6 else -1.0), False
    if name == "Periodic push":
        return 0.0, 0.0, (t > 2 and abs((t - 2) % 4.0) < 0.005)
    return 0.0, 0.0, False


# ============================================================================ simulation
class Simulation:
    DT = 0.005
    SUB = 10
    HOLD_T = 0.7            # robot is held at theta0 for this long after (re)start, like sim.cpp

    LOG_KEYS = ("t", "theta", "theta_true", "thetaRef", "omega", "v", "v_true", "vref", "uL", "uR",
                "x", "heading", "yaw_true", "yawref", "state", "bias")

    def __init__(self, ctrl: Params | None = None, plant: PlantParams | None = None, seed=1):
        self.ctrl = ctrl or Params()
        self.pp = plant or PlantParams()
        self.seed = seed
        self.scenario = "Standard test (firmware sim)"
        self.manual_v = 0.0
        self.manual_yaw = 0.0
        self.push_pending = 0.0
        self.log = {k: deque(maxlen=60000) for k in self.LOG_KEYS}   # 300 s at 200 Hz
        self.reset()

    # ------------------------------------------------------------
    def sync_geometry(self):
        c, q = self.ctrl, self.pp
        c.countsPerRev = 11 * 4 * q.N
        c.wheelRadius = q.r
        c.track = q.track

    def reset(self):
        self.rng = random.Random(self.seed)
        self.sync_geometry()
        self.plant = Plant(self.pp)
        self.plant.th = self.pp.theta0 * DEG
        self.gyro_bias = self.pp.gyroBias * (0.5 + 0.5 * self.rng.gauss(0, 1))
        self.bc = BalanceController(self.ctrl)
        self.bc.configure(self.DT)
        self.bc.request_arm(True)
        self.pipe = deque([(0.0, 0.0)] * (self.pp.delay + 1), maxlen=self.pp.delay + 1)
        self.u_applied = (0.0, 0.0)
        self.t = 0.0
        self.tsim = 0.0         # time since release (scenario clock)
        self.held = True
        for d in self.log.values():
            d.clear()
        self.v_ref = self.yaw_ref = 0.0
        self.tilt_max_since_reset = 0.0
        self.fall_time = None
        self.metrics_reset()

    def metrics_reset(self):
        self.m = dict(n=0, sth2=0.0, sdu2=0.0, su2=0.0, sve2=0.0, nv=0, maxth=0.0, uprev=0.0)

    # ------------------------------------------------------------
    def push(self, rate=None):
        self.push_pending += self.pp.push if rate is None else rate

    def apply_params(self):
        """call after the GUI changed controller params (live)"""
        self.sync_geometry()
        self.bc.configure(self.DT)

    def tick(self):
        """advance one 5 ms control tick"""
        pl, pp, dt = self.plant, self.pp, self.DT
        t = self.t
        # --- command
        if self.scenario.startswith("Manual"):
            vref, yref, push = self.manual_v, self.manual_yaw, False
        else:
            vref, yref, push = scenario_command(self.scenario, self.tsim)
        if push:
            self.push_pending += pp.push
        self.v_ref, self.yaw_ref = vref, yref
        self.bc.set_command(vref, yref)
        # --- physics
        h = dt / self.SUB
        ua = self.u_applied
        for s in range(self.SUB):
            if self.held:
                pl.x = pl.xd = pl.thd = pl.yaw = pl.yawd = pl.xdd = pl.thdd = 0.0
                pl.th = pp.theta0 * DEG
            else:
                pl.step(ua[0], ua[1], h)
                if s == 0 and self.push_pending != 0.0:
                    pl.thd += self.push_pending
                    self.push_pending = 0.0
                    pl.fallen = pl.fallen and abs(pl.th) >= FALL_ANGLE
        if self.held and t + dt >= self.HOLD_T:
            self.held = False
            self.tsim = 0.0
        elif not self.held:
            self.tsim += dt
        # --- sensors
        th, thd = pl.th, pl.thd
        sin, cos = math.sin(th), math.cos(th)
        ax_in = pl.xdd + pp.hImu * (pl.thdd * cos - thd * thd * sin)
        az_in = pp.hImu * (-pl.thdd * sin - thd * thd * cos) + G
        fx = ax_in * cos - az_in * sin
        fz = ax_in * sin + az_in * cos
        effort = 0.5 * (abs(ua[0]) + abs(ua[1]))
        acc_n = pp.accNoise + 0.03 * pp.vibr * effort
        gy_n = pp.gyroNoise + 0.01 * pp.vibr * effort
        g = self.rng.gauss
        inp = Input()
        inp.ax = fx / G + acc_n * g(0, 1)
        inp.az = fz / G + acc_n * g(0, 1)
        inp.aNorm = math.hypot(inp.ax, inp.az)
        inp.gyroPitch = thd + self.gyro_bias + gy_n * g(0, 1)
        inp.gyroYaw = pl.yawd + 0.002 * g(0, 1)
        cpr = self.ctrl.countsPerRev
        psiL = (pl.x - 0.5 * pp.track * pl.yaw) / pp.r - pl.th
        psiR = (pl.x + 0.5 * pp.track * pl.yaw) / pp.r - pl.th
        inp.encL = math.floor(psiL * cpr / (2 * PI))
        inp.encR = math.floor(psiR * cpr / (2 * PI))
        # --- controller + actuator pipeline
        uL, uR = self.bc.step(inp)
        self.pipe.append((uL, uR))
        dL, dR = self.pipe[0]
        scale = 2 ** 10 - 1
        self.u_applied = (round(duty_from_command(dL, pp.dead) * scale) / scale,
                          round(duty_from_command(dR, pp.dead) * scale) / scale)
        self.t = t + dt
        # --- log + metrics
        dbg = self.bc.dbg
        L = self.log
        L["t"].append(self.t); L["theta"].append(dbg["theta"] / DEG); L["theta_true"].append(pl.th / DEG)
        L["thetaRef"].append(dbg["thetaRef"] / DEG); L["omega"].append(dbg["omega"] / DEG)
        L["v"].append(dbg["v"]); L["v_true"].append(pl.xd); L["vref"].append(vref)
        L["uL"].append(uL); L["uR"].append(uR); L["x"].append(pl.x)
        L["heading"].append(dbg["heading"]); L["yaw_true"].append(pl.yawd); L["yawref"].append(yref)
        L["state"].append(self.bc.state); L["bias"].append(dbg["bias"] / DEG)
        if self.fall_time is None and abs(pl.th) > 35 * DEG and not self.held:
            self.fall_time = self.t
        m = self.m
        if self.bc.state == RUNNING and self.tsim > 1.0:
            m["n"] += 1
            m["sth2"] += (pl.th / DEG) ** 2
            m["maxth"] = max(m["maxth"], abs(pl.th / DEG))
            ubar = 0.5 * (uL + uR)
            m["sdu2"] += (ubar - m["uprev"]) ** 2
            m["su2"] += ubar * ubar
            m["sve2"] += (vref - pl.xd) ** 2
        m["uprev"] = 0.5 * (uL + uR)

    def metrics(self):
        m = self.m
        n = max(m["n"], 1)
        return dict(rms_tilt=math.sqrt(m["sth2"] / n), max_tilt=m["maxth"],
                    jitter=math.sqrt(m["sdu2"] / n), u_rms=math.sqrt(m["su2"] / n),
                    rms_verr=math.sqrt(m["sve2"] / n), fall_time=self.fall_time, samples=m["n"])

    # ------------------------------------------------------------
    @property
    def wheel_angles(self):
        """absolute wheel rotation (rad, rolling on the ground) of left / right wheel"""
        pl, pp = self.plant, self.pp
        return ((pl.x - 0.5 * pp.track * pl.yaw) / pp.r, (pl.x + 0.5 * pp.track * pl.yaw) / pp.r)

    def run_headless(self, seconds):
        for _ in range(int(seconds / self.DT)):
            self.tick()
        return self.metrics()


def export_tuned_header(p: Params, name="tuned.h") -> str:
    """text in the style of src/control/tuned.h, ready to copy into the firmware"""
    def f(v):
        t = f"{v:.5g}"
        if "e" not in t and "." not in t:
            t += ".0"
        return t + "f"
    return f"""// Controller defaults. Generated by sim/balancesim (PID tuning simulator).
#pragma once
#include "balance.h"

namespace sbr {{

inline Params tunedParams() {{
  Params p;
  p.kp = {f(p.kp)};  p.ki = {f(p.ki)};   p.kd = {f(p.kd)};     // angle loop
  p.kvp = {f(p.kvp)}; p.kvi = {f(p.kvi)};                  // speed loop
  p.kyp = {f(p.kyp)}; p.kyi = {f(p.kyi)};                  // yaw loop
  p.kHead = {f(p.kHead)};
  p.kBemf = {f(p.kBemf)};                              // back-EMF feed-forward
  p.trimAngle = {f(p.trimAngle)};                      // rad
  p.gyroLpHz = {f(p.gyroLpHz)}; p.speedLpHz = {f(p.speedLpHz)}; p.uLpHz = {f(p.uLpHz)};
  p.vRefSlew = {f(p.vRefSlew)}; p.thetaRefMax = {f(p.thetaRefMax)};
  return p;
}}

}}  // namespace sbr
"""
