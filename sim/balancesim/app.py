"""Main window of the PID tuning simulator."""
from __future__ import annotations

import copy
import csv
import dataclasses
import math
import os
import sys
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt

from . import autotune, core, export, profiles, serial_link
from .core import DEG, PID_SPECS, Params, PlantParams, Simulation, STATE_NAMES, RUNNING, DISARMED, get_tune, set_tune
from .plots import PlotPanel
from .view3d import RobotView
from .widgets import Joystick, ParamRow, apply_dark_theme

V_MAX, YAW_MAX = 0.3, 2.2           # joystick limits (the phone panel allows 0.4 m/s, but 2S + L298 tops out near 0.3 m/s)
FIRMWARE_DEFAULT = Params()          # = src/control/tuned.h (L298)

# plant specs: key, label, lo, hi, step, decimals, tip, scale (display = real * scale)
PLANT_SPECS = [
    ("Robot", None),
    ("mb", "body mass [kg]", 0.2, 0.9, 0.005, 3, "mass above the axle (CHASSIS.md: about 0.38 kg)", 1),
    ("l", "CoM height [mm]", 10, 80, 0.5, 1, "axle to centre of mass: lower = faster falling = harder", 1000),
    ("N", "gear ratio", 10, 100, 1, 0, "JGA25 gearbox ratio", 1),
    ("theta0", "release lean [deg]", -10, 10, 0.1, 1, "initial lean when the robot is let go", 1),
    ("Battery / driver", None),
    ("Vbat", "battery [V]", 5.5, 12.6, 0.1, 1, "2S = 7.4 V, 3S = 11.1 V", 1),
    ("Vdrop", "driver drop [V]", 0.0, 3.0, 0.05, 2, "L298 about 1.8 V, L9110S about 0.3 V", 1),
    ("fric", "gear friction [Nm]", 0.0, 0.15, 0.002, 3, "makes the PWM dead zone", 1),
    ("dead", "ctrl deadzone comp", 0.0, 0.5, 0.01, 2, "dead zone the controller compensates (motor_test value)", 1),
    ("delay", "delay [ticks]", 0, 6, 1, 0, "actuator delay in 5 ms ticks", 1),
    ("Sensors / disturbance", None),
    ("vibr", "vibration", 0.0, 5.0, 0.1, 1, "motor vibration into the IMU (1 = nominal)", 1),
    ("gyroNoise", "gyro noise [rad/s]", 0.0, 0.03, 0.0005, 4, "", 1),
    ("accNoise", "accel noise [g]", 0.0, 0.1, 0.001, 3, "", 1),
    ("gyroBias", "gyro bias [rad/s]", 0.0, 0.1, 0.001, 3, "static offset after calibration", 1),
    ("push", "push strength [rad/s]", 0.05, 2.0, 0.05, 2, "kick on the tilt rate (Push buttons / Space)", 1),
]

PLANT_PRESETS = {
    "Nominal: 3S 11.1 V + L298": {},
    "2S 7.4 V + L298": dict(Vbat=7.4, dead=0.30),
    "2S + low-drop driver (L9110S)": dict(Vdrop=0.3, dead=0.10, fric=0.05),
    "Heavy battery (+25 % mass)": dict(mb=0.48),
    "Light robot (-20 % mass)": dict(mb=0.31),
    "Tall robot (CoM 55 mm)": dict(l=0.055),
    "Noisy IMU (3x vibration)": dict(vibr=3.0, gyroNoise=0.008),
    "Slow loop (3 ticks delay)": dict(delay=3),
    "Low battery 6.4 V": dict(Vbat=6.4),
}


class TuneWorker(QtCore.QThread):
    progress = QtCore.pyqtSignal(int, int, float, str)
    done = QtCore.pyqtSignal(object, float, float)

    def __init__(self, ctrl, plant, evals):
        super().__init__()
        self.ctrl, self.plant, self.evals = copy.deepcopy(ctrl), copy.deepcopy(plant), evals
        self._stop = False

    def stop(self):
        self._stop = True

    def run(self):
        sync = Simulation(self.ctrl, self.plant)        # fills countsPerRev / radius / track from the plant
        best, c0, c1 = autotune.autotune(self.ctrl, self.plant, self.evals,
                                         progress=lambda e, n, c, st: self.progress.emit(e, n, c, st), stop=lambda: self._stop)
        self.done.emit(best, c0, c1)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Simulink - Self Balancing Robot PID Tuning")
        self.resize(1750, 950)
        self.sim = Simulation(Params(), PlantParams())
        self.running = True
        self.speed = 1.0
        self.acc = 0.0
        self.last_wall = time.perf_counter()
        self.keys = set()
        self.joy = (0.0, 0.0)
        self.link = serial_link.RobotLink()
        self.fallen_at = None
        self.dirty = False
        self.current_profile = "(unsaved)"
        self.ref_metrics = None

        self._build_ui()
        self._build_actions()
        self.load_last_session()
        self.update_param_rows()
        QtWidgets.QApplication.instance().installEventFilter(self)

        self.sim_timer = QtCore.QTimer(self)
        self.sim_timer.timeout.connect(self.on_sim_timer)
        self.sim_timer.start(16)
        self.plot_timer = QtCore.QTimer(self)
        self.plot_timer.timeout.connect(self.on_plot_timer)
        self.plot_timer.start(90)
        self.link_timer = QtCore.QTimer(self)
        self.link_timer.timeout.connect(self.on_link_timer)
        self.link_timer.start(80)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        # ---------------- left: tabs
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self._tab_pid(), "PID tuning")
        self.tabs.addTab(self._tab_run(), "Run / drive")
        self.tabs.addTab(self._tab_plant(), "Robot (plant)")
        self.tabs.addTab(self._tab_metrics(), "Metrics")
        self.tabs.addTab(self._tab_robot_link(), "Real robot")
        self.tabs.setMinimumWidth(430)

        # ---------------- centre: 3D + HUD
        self.view = RobotView()
        self.hud = QtWidgets.QLabel(self.view)
        self.hud.setStyleSheet("background:rgba(0,0,0,150);color:#e6e6e6;padding:6px;font-family:monospace;font-size:12px;border-radius:4px")
        self.hud.move(8, 8)
        self.banner = QtWidgets.QLabel("", self.view)
        self.banner.setStyleSheet("background:rgba(160,30,30,200);color:white;padding:8px;font-size:18px;font-weight:bold;border-radius:6px")
        self.banner.hide()

        cam = QtWidgets.QHBoxLayout()
        for txt, mode in (("Follow 3/4", "follow"), ("Side", "side"), ("Front", "front"), ("Top", "top"), ("Free", "free")):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, m=mode: self.view.set_mode(m))
            cam.addWidget(b)
        self.chk_trail = QtWidgets.QCheckBox("path trail")
        self.chk_trail.setChecked(True)
        self.chk_trail.toggled.connect(self.view.set_trail)
        b = QtWidgets.QPushButton("clear trail")
        b.clicked.connect(self.view.clear_trail)
        cam.addWidget(self.chk_trail); cam.addWidget(b); cam.addStretch(1)
        centre = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(centre)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.addWidget(self.view, 1)
        cl.addLayout(cam)

        # ---------------- right: plots
        self.plots = PlotPanel()
        pl_ctl = QtWidgets.QHBoxLayout()
        pl_ctl.addWidget(QtWidgets.QLabel("window"))
        self.cb_win = QtWidgets.QComboBox()
        for s in (5, 10, 20, 40, 80):
            self.cb_win.addItem(f"{s} s", s)
        self.cb_win.setCurrentIndex(1)
        self.cb_win.currentIndexChanged.connect(lambda: setattr(self.plots, "window_s", float(self.cb_win.currentData())))
        pl_ctl.addWidget(self.cb_win)
        pl_ctl.addWidget(QtWidgets.QLabel("bottom plot"))
        self.cb_ch4 = QtWidgets.QComboBox()
        self.cb_ch4.addItems(["Yaw rate", "Position / heading", "Gyro bias", "Tilt rate"])
        self.cb_ch4.currentIndexChanged.connect(self.plots.set_ch4)
        pl_ctl.addWidget(self.cb_ch4)
        b1 = QtWidgets.QPushButton("Pin current run as reference")
        b1.setToolTip("Overlays this run (dotted grey) on later runs: A/B compare two tunes")
        b1.clicked.connect(self.pin_reference)
        b2 = QtWidgets.QPushButton("Clear ref")
        b2.clicked.connect(lambda: (self.plots.clear_reference(), setattr(self, "ref_metrics", None)))
        pl_ctl.addWidget(b1); pl_ctl.addWidget(b2); pl_ctl.addStretch(1)
        right = QtWidgets.QWidget()
        rl = QtWidgets.QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.addWidget(self.plots, 1)
        rl.addLayout(pl_ctl)

        split = QtWidgets.QSplitter(Qt.Horizontal)
        split.addWidget(self.tabs)
        split.addWidget(centre)
        split.addWidget(right)
        split.setStretchFactor(0, 0); split.setStretchFactor(1, 3); split.setStretchFactor(2, 3)
        split.setSizes([450, 650, 650])
        self.setCentralWidget(split)
        self.status = self.statusBar()
        self.lbl_profile = QtWidgets.QLabel()
        self.status.addPermanentWidget(self.lbl_profile)
        self.status.showMessage("WASD / arrows drive · Space push · R restart · P pause", 8000)

    def _scroll(self, widget):
        sa = QtWidgets.QScrollArea()
        sa.setWidgetResizable(True)
        sa.setFrameShape(QtWidgets.QFrame.NoFrame)
        sa.setWidget(widget)
        return sa

    def _tab_pid(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setSpacing(4)
        self.rows = {}
        box = None
        for spec in PID_SPECS:
            if spec[1] is None:
                box = QtWidgets.QGroupBox(spec[0])
                QtWidgets.QVBoxLayout(box).setSpacing(3)
                lay.addWidget(box)
                continue
            key, label, lo, hi, step, dec, tip = spec
            r = ParamRow(key, label, lo, hi, step, dec, tip)
            r.changed.connect(self.on_ctrl_param)
            box.layout().addWidget(r)
            self.rows[key] = r
        # profile controls
        pb = QtWidgets.QGroupBox("Save / load tune")
        pl = QtWidgets.QGridLayout(pb)
        self.cb_prof = QtWidgets.QComboBox()
        self.cb_prof.setMinimumWidth(160)
        bl = QtWidgets.QPushButton("Load"); bl.clicked.connect(self.load_selected_profile)
        bs = QtWidgets.QPushButton("Save current tune…"); bs.clicked.connect(self.save_profile_dialog)
        bd = QtWidgets.QPushButton("Delete"); bd.clicked.connect(self.delete_selected_profile)
        bf = QtWidgets.QPushButton("Firmware defaults"); bf.clicked.connect(self.reset_to_defaults)
        bf.setToolTip("values of src/control/tuned.h")
        be = QtWidgets.QPushButton("Export tuned.h…"); be.clicked.connect(self.export_header)
        bc = QtWidgets.QPushButton("Copy serial commands"); bc.clicked.connect(self.copy_serial)
        bb = QtWidgets.QPushButton("💾 Save config → output/<name>/  (flash bundle)")
        bb.setToolTip("Writes robot_tune.json, tuned.h, serial commands, sim log, plots, sweep, FLASH.md and apply_tune.py "
                      "into sim/output/<name>/ for the firmware session")
        bb.clicked.connect(self.save_bundle)
        bb.setStyleSheet("font-weight:bold;padding:6px")
        pl.addWidget(self.cb_prof, 0, 0, 1, 2); pl.addWidget(bl, 0, 2); pl.addWidget(bd, 0, 3)
        pl.addWidget(bs, 1, 0, 1, 2); pl.addWidget(bf, 1, 2, 1, 2)
        pl.addWidget(be, 2, 0, 1, 2); pl.addWidget(bc, 2, 2, 1, 2)
        self.notes = QtWidgets.QLineEdit()
        self.notes.setPlaceholderText("notes stored with the tune (optional)")
        pl.addWidget(self.notes, 3, 0, 1, 4)
        pl.addWidget(bb, 4, 0, 1, 4)
        lay.addWidget(pb)
        ab = QtWidgets.QGroupBox("Auto-tune")
        al = QtWidgets.QGridLayout(ab)
        self.btn_auto = QtWidgets.QPushButton("Auto-tune PID for this robot")
        self.btn_auto.setToolTip("Nelder-Mead on 8 plant variations (mass, battery, noise, friction, delay, wrong gains). "
                                 "Uses the Robot tab settings; starts from the current gains. About 1-3 minutes.")
        self.btn_auto.clicked.connect(self.start_autotune)
        self.sp_evals = QtWidgets.QSpinBox(); self.sp_evals.setRange(60, 2000); self.sp_evals.setValue(400); self.sp_evals.setSuffix(" evals")
        self.bar_auto = QtWidgets.QProgressBar(); self.bar_auto.setTextVisible(True); self.bar_auto.setFormat("")
        self.lbl_auto = QtWidgets.QLabel("")
        self.lbl_auto.setWordWrap(True)
        al.addWidget(self.btn_auto, 0, 0, 1, 2); al.addWidget(self.sp_evals, 0, 2)
        al.addWidget(self.bar_auto, 1, 0, 1, 3); al.addWidget(self.lbl_auto, 2, 0, 1, 3)
        lay.addWidget(ab)
        lay.addStretch(1)
        self.refresh_profiles()
        return self._scroll(w)

    def _tab_run(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        g = QtWidgets.QGroupBox("Scenario")
        gl = QtWidgets.QVBoxLayout(g)
        self.cb_scn = QtWidgets.QComboBox()
        self.cb_scn.addItems(core.SCENARIOS)
        self.cb_scn.setCurrentText(self.sim.scenario)
        self.cb_scn.currentTextChanged.connect(self.on_scenario)
        gl.addWidget(self.cb_scn)
        self.chk_auto = QtWidgets.QCheckBox("auto-restart 1.5 s after a fall")
        self.chk_auto.setChecked(False)
        gl.addWidget(self.chk_auto)
        row = QtWidgets.QHBoxLayout()
        self.cb_speed = QtWidgets.QComboBox()
        for s in (0.1, 0.25, 0.5, 1, 2, 4, 8):
            self.cb_speed.addItem(f"{s}x", s)
        self.cb_speed.setCurrentIndex(3)
        self.cb_speed.currentIndexChanged.connect(lambda: setattr(self, "speed", float(self.cb_speed.currentData())))
        row.addWidget(QtWidgets.QLabel("sim speed")); row.addWidget(self.cb_speed)
        row.addWidget(QtWidgets.QLabel("noise seed"))
        self.sp_seed = QtWidgets.QSpinBox(); self.sp_seed.setRange(0, 9999); self.sp_seed.setValue(1)
        self.sp_seed.valueChanged.connect(lambda v: setattr(self.sim, "seed", v))
        row.addWidget(self.sp_seed)
        gl.addLayout(row)
        lay.addWidget(g)

        g2 = QtWidgets.QGroupBox("Remote control (phone panel equivalent)")
        l2 = QtWidgets.QVBoxLayout(g2)
        self.joy_w = Joystick()
        self.joy_w.moved.connect(self.on_joystick)
        l2.addWidget(self.joy_w, 1)
        lim = QtWidgets.QHBoxLayout()
        self.sp_vmax = QtWidgets.QDoubleSpinBox(); self.sp_vmax.setRange(0.05, 1.0); self.sp_vmax.setSingleStep(0.05)
        self.sp_vmax.setValue(V_MAX); self.sp_vmax.setSuffix(" m/s")
        self.sp_vmax.setToolTip("stick full scale. With 2S + L298 the motors saturate near 0.3 m/s: above that the robot falls")
        self.sp_ymax = QtWidgets.QDoubleSpinBox(); self.sp_ymax.setRange(0.2, 5.0); self.sp_ymax.setSingleStep(0.1)
        self.sp_ymax.setValue(YAW_MAX); self.sp_ymax.setSuffix(" rad/s")
        for sp in (self.sp_vmax, self.sp_ymax):
            sp.valueChanged.connect(lambda _=0: self._apply_manual())
        lim.addWidget(QtWidgets.QLabel("max speed")); lim.addWidget(self.sp_vmax)
        lim.addWidget(QtWidgets.QLabel("max turn")); lim.addWidget(self.sp_ymax)
        l2.addLayout(lim)
        self.lbl_cmd = QtWidgets.QLabel("vRef 0.00 m/s   turn 0.00 rad/s")
        self.lbl_cmd.setAlignment(Qt.AlignCenter)
        l2.addWidget(self.lbl_cmd)
        l2.addWidget(QtWidgets.QLabel("Keyboard: W/S or ↑/↓ speed · A/D or ←/→ turn"))
        lay.addWidget(g2, 1)

        g3 = QtWidgets.QGroupBox("Disturbance")
        l3 = QtWidgets.QHBoxLayout(g3)
        bpb = QtWidgets.QPushButton("◀ Push back (Shift+Space)")
        bpf = QtWidgets.QPushButton("Push forward ▶ (Space)")
        bpb.clicked.connect(lambda: self.sim.push(-self.sim.pp.push))
        bpf.clicked.connect(lambda: self.sim.push(+self.sim.pp.push))
        l3.addWidget(bpb); l3.addWidget(bpf)
        lay.addWidget(g3)

        g4 = QtWidgets.QGroupBox("Run")
        l4 = QtWidgets.QHBoxLayout(g4)
        self.btn_run = QtWidgets.QPushButton("⏸ Pause (P)")
        self.btn_run.clicked.connect(self.toggle_run)
        br = QtWidgets.QPushButton("⟲ Restart (R)")
        br.clicked.connect(self.restart)
        bst = QtWidgets.QPushButton("Step 1 tick")
        bst.clicked.connect(self.single_step)
        l4.addWidget(self.btn_run); l4.addWidget(br); l4.addWidget(bst)
        lay.addWidget(g4)
        return w

    def _tab_plant(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        pb = QtWidgets.QGroupBox("Presets")
        pl = QtWidgets.QHBoxLayout(pb)
        self.cb_pp = QtWidgets.QComboBox()
        self.cb_pp.addItems(list(PLANT_PRESETS))
        bp = QtWidgets.QPushButton("Apply")
        bp.clicked.connect(self.apply_plant_preset)
        pl.addWidget(self.cb_pp, 1); pl.addWidget(bp)
        lay.addWidget(pb)
        self.prow = {}
        box = None
        for spec in PLANT_SPECS:
            if spec[1] is None:
                box = QtWidgets.QGroupBox(spec[0])
                QtWidgets.QVBoxLayout(box).setSpacing(3)
                lay.addWidget(box)
                continue
            key, label, lo, hi, step, dec, tip, scale = spec
            r = ParamRow(key, label, lo, hi, step, dec, tip)
            r.scale = scale
            r.changed.connect(self.on_plant_param)
            box.layout().addWidget(r)
            self.prow[key] = r
        note = QtWidgets.QLabel("Mass / CoM / gear ratio come from CHASSIS.md and cad/generate_chassis.py. "
                                "Changing them while running is live; the 3D model uses the real chassis STL.")
        note.setWordWrap(True)
        note.setStyleSheet("color:#8a909a")
        lay.addWidget(note)
        lay.addStretch(1)
        return self._scroll(w)

    def _tab_metrics(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        g = QtWidgets.QGroupBox("Live metrics (RUNNING state, after 1 s)")
        gl = QtWidgets.QGridLayout(g)
        self.mlbl = {}
        items = [("rms_tilt", "RMS tilt [deg]"), ("max_tilt", "max tilt [deg]"), ("jitter", "command jitter"),
                 ("u_rms", "RMS motor cmd"), ("rms_verr", "RMS speed error [m/s]"), ("fall", "result")]
        for i, (k, name) in enumerate(items):
            gl.addWidget(QtWidgets.QLabel(name), i, 0)
            lb = QtWidgets.QLabel("-")
            lb.setStyleSheet("font-family:monospace;font-size:14px")
            gl.addWidget(lb, i, 1)
            self.mlbl[k] = lb
            lr = QtWidgets.QLabel("")
            lr.setStyleSheet("font-family:monospace;color:#8a909a")
            gl.addWidget(lr, i, 2)
            self.mlbl[k + "_ref"] = lr
        lay.addWidget(g)
        hint = QtWidgets.QLabel("Firmware sim reference (tuned.h): RMS tilt ≈ 1.2°, max ≈ 5°, jitter ≈ 0.02, RMS speed error ≈ 0.09 m/s.")
        hint.setWordWrap(True); hint.setStyleSheet("color:#8a909a")
        lay.addWidget(hint)
        sg = QtWidgets.QGroupBox("Robustness sweep (headless, 9 plants × 14 s)")
        sl = QtWidgets.QVBoxLayout(sg)
        bsw = QtWidgets.QPushButton("Run sweep with the current tune")
        bsw.clicked.connect(self.run_sweep)
        self.sweep_out = QtWidgets.QPlainTextEdit()
        self.sweep_out.setReadOnly(True)
        self.sweep_out.setStyleSheet("font-family:monospace")
        sl.addWidget(bsw); sl.addWidget(self.sweep_out)
        lay.addWidget(sg, 1)
        ge = QtWidgets.QHBoxLayout()
        b1 = QtWidgets.QPushButton("Export log to CSV…"); b1.clicked.connect(self.export_csv)
        b2 = QtWidgets.QPushButton("Screenshot…"); b2.clicked.connect(self.screenshot)
        ge.addWidget(b1); ge.addWidget(b2)
        lay.addLayout(ge)
        return w

    def _tab_robot_link(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        info = QtWidgets.QLabel("Send the tuned gains to the real ESP32 over USB serial (firmware console: "
                                "<code>kp=9.5</code>, <code>get</code>, <code>save</code>, <code>arm</code>, <code>stop</code>, 115200 baud). "
                                "Switch the robot off its motors when flashing; do not use USB and the buck at once.")
        info.setWordWrap(True)
        lay.addWidget(info)
        row = QtWidgets.QHBoxLayout()
        self.cb_port = QtWidgets.QComboBox()
        self.cb_port.setEditable(True)
        br = QtWidgets.QPushButton("↻"); br.setFixedWidth(30); br.clicked.connect(self.refresh_ports)
        self.btn_conn = QtWidgets.QPushButton("Connect"); self.btn_conn.clicked.connect(self.toggle_serial)
        row.addWidget(self.cb_port, 1); row.addWidget(br); row.addWidget(self.btn_conn)
        lay.addLayout(row)
        row2 = QtWidgets.QGridLayout()
        for i, (txt, fn) in enumerate((("Send gains", lambda: self.send_gains(False)),
                                      ("Send gains + save to flash", lambda: self.send_gains(True)),
                                      ("Read from robot (get)", lambda: self.link.send("get")),
                                      ("ARM", lambda: self.link.send("arm")), ("STOP", lambda: self.link.send("stop")))):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(fn)
            row2.addWidget(b, i // 2, i % 2)
        lay.addLayout(row2)
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(500)
        self.console.setStyleSheet("font-family:monospace")
        lay.addWidget(self.console, 1)
        self.ed_cmd = QtWidgets.QLineEdit()
        self.ed_cmd.setPlaceholderText("type a console command and press Enter")
        self.ed_cmd.returnPressed.connect(lambda: (self.link.send(self.ed_cmd.text()), self.console.appendPlainText("> " + self.ed_cmd.text()), self.ed_cmd.clear()))
        lay.addWidget(self.ed_cmd)
        if not serial_link.HAVE_SERIAL:
            self.console.appendPlainText("pyserial not installed: pip install pyserial")
        self.refresh_ports()
        return w

    def _build_actions(self):
        mb = self.menuBar()
        fm = mb.addMenu("&File")
        for txt, fn, key in (("Save config → output/<name>/ (flash bundle)…", self.save_bundle, "Ctrl+Shift+S"),
                             ("Save tune…", self.save_profile_dialog, "Ctrl+S"), ("Open tune file…", self.open_profile_file, "Ctrl+O"),
                             ("Export tuned.h…", self.export_header, "Ctrl+E"), ("Export log CSV…", self.export_csv, None),
                             ("Screenshot…", self.screenshot, "F12"), ("Quit", self.close, "Ctrl+Q")):
            a = fm.addAction(txt)
            a.triggered.connect(fn)
            if key:
                a.setShortcut(key)
        sm = mb.addMenu("&Simulation")
        a = sm.addAction("Pause / resume"); a.triggered.connect(self.toggle_run); a.setShortcut("P")
        a = sm.addAction("Restart"); a.triggered.connect(self.restart); a.setShortcut("R")
        hm = mb.addMenu("&Help")
        a = hm.addAction("Keys")
        a.triggered.connect(lambda: QtWidgets.QMessageBox.information(self, "Keys",
            "W/S, ↑/↓  speed\nA/D, ←/→  turn\nSpace  push forward   Shift+Space  push back\nP pause   R restart\n"
            "Mouse on 3D: left drag rotate, wheel zoom, middle drag pan (Free camera)"))

    # ------------------------------------------------------------------ parameters
    def update_param_rows(self, baseline=True):
        t = get_tune(self.sim.ctrl)
        for k, r in self.rows.items():
            r.set_value(t[k], as_baseline=baseline)
        for k, r in self.prow.items():
            r.set_value(getattr(self.sim.pp, k) * r.scale, as_baseline=baseline)

    def on_ctrl_param(self, key, value):
        set_tune(self.sim.ctrl, {key: value})
        self.sim.apply_params()
        self.dirty = True
        self._title()

    def on_plant_param(self, key, value):
        r = self.prow[key]
        v = value / r.scale
        setattr(self.sim.pp, key, int(round(v)) if key == "delay" else v)
        if key == "delay":
            from collections import deque
            n = self.sim.pp.delay + 1
            self.sim.pipe = deque(list(self.sim.pipe)[-n:] if len(self.sim.pipe) >= n else [(0.0, 0.0)] * (n - len(self.sim.pipe)) + list(self.sim.pipe), maxlen=n)
        self.sim.apply_params()
        self.dirty = True
        self._title()

    def apply_plant_preset(self):
        base = PlantParams()
        keep = ("theta0", "push", "gyroNoise", "accNoise", "gyroBias")
        for f in dataclasses.fields(base):
            if f.name not in keep:
                setattr(self.sim.pp, f.name, getattr(base, f.name))
        for k, v in PLANT_PRESETS[self.cb_pp.currentText()].items():
            setattr(self.sim.pp, k, v)
        self.update_param_rows(baseline=False)
        self.restart()

    def reset_to_defaults(self):
        set_tune(self.sim.ctrl, get_tune(FIRMWARE_DEFAULT))
        self.sim.apply_params()
        self.update_param_rows(baseline=False)

    def _title(self):
        self.lbl_profile.setText(f"tune: {self.current_profile}{' *' if self.dirty else ''}")

    # ------------------------------------------------------------------ auto-tune
    def start_autotune(self):
        if getattr(self, "tuner", None) is not None and self.tuner.isRunning():
            self.tuner.stop()
            self.btn_auto.setText("stopping…")
            return
        self.tuner = TuneWorker(self.sim.ctrl, self.sim.pp, self.sp_evals.value())
        self.tuner.progress.connect(self.on_tune_progress)
        self.tuner.done.connect(self.on_tune_done)
        self.btn_auto.setText("Stop auto-tune")
        self.bar_auto.setRange(0, 100)
        self.lbl_auto.setText("running… the simulation keeps running meanwhile")
        self.tuner.start()

    def on_tune_progress(self, e, n, cost, stage):
        self.bar_auto.setValue(int(100 * e / max(n, 1)))
        self.bar_auto.setFormat(f"{stage}  {e}/{n}")
        self.lbl_auto.setText(f"best cost so far {cost:.3f}")

    def on_tune_done(self, best, c0, c1):
        self.btn_auto.setText("Auto-tune PID for this robot")
        self.bar_auto.setValue(100)
        if c1 < c0:
            set_tune(self.sim.ctrl, {k: v for k, v in get_tune(best).items()})
            self.sim.apply_params()
            self.update_param_rows(baseline=False)
            self.lbl_auto.setText(f"applied. cost {c0:.2f} → {c1:.2f}. Check the plots, then Save current tune…")
            self.restart()
        else:
            self.lbl_auto.setText(f"no improvement (cost {c0:.2f}); gains unchanged")

    # ------------------------------------------------------------------ profiles
    def refresh_profiles(self, select=None):
        self.cb_prof.clear()
        self.cb_prof.addItems(profiles.list_profiles())
        if select:
            i = self.cb_prof.findText(select)
            if i >= 0:
                self.cb_prof.setCurrentIndex(i)

    def save_profile_dialog(self):
        name, ok = QtWidgets.QInputDialog.getText(self, "Save tune", "Name of this tune:",
                                                  text=self.current_profile if self.current_profile != "(unsaved)" else time.strftime("tune_%Y%m%d_%H%M"))
        if not ok or not name.strip():
            return
        m = self.sim.metrics()
        m = {k: v for k, v in m.items() if v is not None}
        path = profiles.save_profile(name, self.sim.ctrl, self.sim.pp, self.notes.text(), m)
        self.current_profile, self.dirty = name, False
        self._title()
        self.refresh_profiles(select=profiles._safe(name))
        self.status.showMessage(f"saved {path}", 6000)

    def _load_data(self, data, name):
        profiles.apply_profile(data, self.sim.ctrl, self.sim.pp)
        self.notes.setText(data.get("notes", ""))
        self.sim.apply_params()
        self.update_param_rows(baseline=True)
        self.current_profile, self.dirty = name, False
        self._title()
        self.restart()

    def load_selected_profile(self):
        n = self.cb_prof.currentText()
        if n:
            self._load_data(profiles.load_profile(n), n)
            self.status.showMessage(f"loaded tune {n}", 4000)

    def open_profile_file(self):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open tune", profiles.PROFILE_DIR, "Tune (*.json)")
        if p:
            self._load_data(profiles.load_profile(p), os.path.splitext(os.path.basename(p))[0])

    def delete_selected_profile(self):
        n = self.cb_prof.currentText()
        if n and QtWidgets.QMessageBox.question(self, "Delete", f"Delete tune '{n}'?") == QtWidgets.QMessageBox.Yes:
            profiles.delete_profile(n)
            self.refresh_profiles()

    def load_last_session(self):
        p = profiles.path_for(profiles.LAST)
        if os.path.exists(p):
            try:
                profiles.apply_profile(profiles.load_profile(p), self.sim.ctrl, self.sim.pp)
                self.sim.apply_params()
                self.current_profile = "(last session)"
            except Exception as e:
                print("could not restore the last session:", e)
        self._title()

    def save_bundle(self):
        name, ok = QtWidgets.QInputDialog.getText(self, "Save config", f"Folder name in sim/output/ (blank = {export.next_name()}):")
        if not ok:
            return
        QtWidgets.QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            folder = export.export_bundle(self.sim, name.strip() or None, self.notes.text())
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        profiles.save_profile(os.path.basename(folder), self.sim.ctrl, self.sim.pp, self.notes.text())
        self.current_profile, self.dirty = os.path.basename(folder), False
        self._title()
        self.refresh_profiles(select=os.path.basename(folder))
        QtWidgets.QMessageBox.information(self, "Saved", f"Flash bundle written to:\n{folder}\n\nOpen FLASH.md there for the steps.")

    def export_header(self):
        p, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export tuned.h", os.path.join(profiles.PROFILE_DIR, "tuned.h"), "Header (*.h)")
        if p:
            with open(p, "w") as f:
                f.write(core.export_tuned_header(self.sim.ctrl))
            self.status.showMessage(f"wrote {p}  (copy it to src/control/tuned.h)", 8000)

    def copy_serial(self):
        lines = [f"{n}={getattr(self.sim.ctrl, a) * s:.5f}" for n, (a, s) in serial_link.FIRMWARE_PARAMS.items()]
        QtWidgets.QApplication.clipboard().setText("\n".join(lines) + "\nsave\n")
        self.status.showMessage("serial commands copied: paste them in the robot's serial console", 6000)

    # ------------------------------------------------------------------ run control
    def restart(self):
        self.sim.reset()
        self.sim.manual_v, self.sim.manual_yaw = self._manual_cmd()
        self.fallen_at = None
        self.view.clear_trail()
        self.banner.hide()

    def toggle_run(self):
        self.running = not self.running
        self.btn_run.setText("⏸ Pause (P)" if self.running else "▶ Resume (P)")

    def single_step(self):
        self.running = False
        self.btn_run.setText("▶ Resume (P)")
        self.sim.tick()
        self.on_plot_timer()

    def on_scenario(self, name):
        self.sim.scenario = name
        self.restart()

    def pin_reference(self):
        self.plots.pin_reference(self.sim.log)
        self.ref_metrics = self.sim.metrics()
        self.status.showMessage("current run pinned as dotted grey reference", 4000)

    def on_sim_timer(self):
        now = time.perf_counter()
        wall = min(now - self.last_wall, 0.1)
        self.last_wall = now
        if self.running:
            self.acc += wall * self.speed
            n = int(self.acc / self.sim.DT)
            self.acc -= n * self.sim.DT
            for _ in range(min(n, 400)):
                self.sim.tick()
            self.after_ticks()
        pl = self.sim.plant
        wl, wr = self.sim.wheel_angles
        self.view.set_pose(pl.px, pl.py, pl.yaw, pl.th, wl, wr, self.sim.pp.r)
        self.update_hud()

    def after_ticks(self):
        s = self.sim
        down = abs(s.plant.th) >= core.FALL_ANGLE - 1e-6 or (s.bc.state == DISARMED and not s.held and s.t > 2.0 and s.fall_time is not None)
        if down and self.fallen_at is None and s.fall_time is not None:
            self.fallen_at = s.t
            self.banner.setText(f"FELL at t = {s.fall_time:.2f} s")
            self.banner.adjustSize(); self.banner.move(max(8, (self.view.width() - self.banner.width()) // 2), 60)
            self.banner.show()
        if self.fallen_at is not None and self.chk_auto.isChecked() and s.t - self.fallen_at > 1.5:
            self.restart()

    def update_hud(self):
        s, pl, d = self.sim, self.sim.plant, self.sim.bc.dbg
        state = "HELD" if s.held else STATE_NAMES[s.bc.state]
        self.hud.setText(f"t {s.t:6.2f} s   {state}\n"
                         f"tilt  {pl.th / DEG:+6.2f}° (est {d['theta'] / DEG:+6.2f}°)\n"
                         f"speed {pl.xd:+6.3f} m/s  (ref {s.v_ref:+.2f})\n"
                         f"u     {s.u_applied[0]:+.2f} / {s.u_applied[1]:+.2f}\n"
                         f"pos   {pl.x:+6.2f} m   yaw {math.degrees(pl.yaw):+6.1f}°")
        self.hud.adjustSize()

    def on_plot_timer(self):
        self.plots.refresh(self.sim)
        m = self.sim.metrics()
        fmt = {"rms_tilt": "{:.2f}", "max_tilt": "{:.2f}", "jitter": "{:.4f}", "u_rms": "{:.3f}", "rms_verr": "{:.3f}"}
        for k, f in fmt.items():
            self.mlbl[k].setText(f.format(m[k]) if m["samples"] else "-")
            self.mlbl[k + "_ref"].setText(("ref " + f.format(self.ref_metrics[k])) if self.ref_metrics and self.ref_metrics["samples"] else "")
        ft = m["fall_time"]
        self.mlbl["fall"].setText(f"FELL at {ft:.2f} s" if ft is not None else ("balancing" if m["samples"] else "-"))
        self.mlbl["fall"].setStyleSheet("font-family:monospace;font-size:14px;color:" + ("#e8604c" if ft is not None else "#5cc28a"))

    # ------------------------------------------------------------------ input (keyboard + joystick)
    def _manual_cmd(self):
        k = self.keys
        v = (Qt.Key_W in k or Qt.Key_Up in k) - (Qt.Key_S in k or Qt.Key_Down in k)
        y = (Qt.Key_A in k or Qt.Key_Left in k) - (Qt.Key_D in k or Qt.Key_Right in k)
        jx, jy = self.joy
        vm, ym = self.sp_vmax.value(), self.sp_ymax.value()
        return (max(-vm, min(vm, (v + jy) * vm)), max(-ym, min(ym, (y - jx) * ym)))

    def _apply_manual(self):
        v, y = self._manual_cmd()
        if (v != 0 or y != 0) and not self.sim.scenario.startswith("Manual"):
            self.cb_scn.setCurrentIndex(0)      # touching the controls switches to manual drive
        self.sim.manual_v, self.sim.manual_yaw = v, y
        self.lbl_cmd.setText(f"vRef {v:+.2f} m/s   turn {y:+.2f} rad/s")

    def on_joystick(self, x, y):
        self.joy = (x, y)
        self._apply_manual()

    def eventFilter(self, obj, ev):
        t = ev.type()
        if t in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease) and not ev.isAutoRepeat():
            fw = QtWidgets.QApplication.focusWidget()
            if isinstance(fw, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit, QtWidgets.QPlainTextEdit)) or not self.isActiveWindow():
                return False
            k = ev.key()
            if k in (Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D, Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right):
                (self.keys.add if t == QtCore.QEvent.KeyPress else self.keys.discard)(k)
                self._apply_manual()
                return True
            if t == QtCore.QEvent.KeyPress and k == Qt.Key_Space:
                self.sim.push(-self.sim.pp.push if ev.modifiers() & Qt.ShiftModifier else self.sim.pp.push)
                return True
        elif t == QtCore.QEvent.WindowDeactivate:
            self.keys.clear()
            self._apply_manual()
        return super().eventFilter(obj, ev)

    # ------------------------------------------------------------------ robustness sweep
    def run_sweep(self):
        base_c, base_p = self.sim.ctrl, self.sim.pp
        cases = [("nominal", {}), ("mass +20 %", dict(mb=base_p.mb * 1.2)), ("mass -20 %", dict(mb=base_p.mb * 0.8)),
                 ("battery 6.8 V", dict(Vbat=6.8)), ("battery 8.2 V", dict(Vbat=8.2)), ("vibration x2", dict(vibr=2.0)),
                 ("friction x1.5", dict(fric=base_p.fric * 1.5)), ("3 ticks delay", dict(delay=3)), ("gyro bias 0.05", dict(gyroBias=0.05))]
        out = [f"{'case':16s} {'fell':>5s} {'rmsTilt':>8s} {'maxTilt':>8s} {'jitter':>7s} {'vErr':>6s}"]
        QtWidgets.QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            for name, ov in cases:
                p = dataclasses.replace(base_p, **ov)
                s = Simulation(copy.deepcopy(base_c), p, seed=self.sim.seed)
                s.scenario = "Standard test (firmware sim)"
                m = s.run_headless(14)
                fell = "FELL" if m["fall_time"] is not None else "ok"
                out.append(f"{name:16s} {fell:>5s} {m['rms_tilt']:8.2f} {m['max_tilt']:8.2f} {m['jitter']:7.3f} {m['rms_verr']:6.3f}")
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        nf = sum(1 for l in out[1:] if " FELL " in l)
        out.append(f"\n{len(cases) - nf}/{len(cases)} cases balance")
        self.sweep_out.setPlainText("\n".join(out))

    # ------------------------------------------------------------------ export
    def export_csv(self):
        p, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export log", os.path.join(profiles.PROFILE_DIR, time.strftime("run_%Y%m%d_%H%M%S.csv")), "CSV (*.csv)")
        if not p:
            return
        L = self.sim.log
        keys = list(L)
        with open(p, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(keys)
            for row in zip(*[L[k] for k in keys]):
                w.writerow([f"{x:.6g}" for x in row])
        self.status.showMessage(f"wrote {p}", 6000)

    def screenshot(self):
        p, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Screenshot", os.path.join(profiles.PROFILE_DIR, time.strftime("shot_%Y%m%d_%H%M%S.png")), "PNG (*.png)")
        if p:
            self.grab().save(p)
            self.status.showMessage(f"wrote {p}", 6000)

    # ------------------------------------------------------------------ real robot link
    def refresh_ports(self):
        self.cb_port.clear()
        for dev, desc in serial_link.ports():
            self.cb_port.addItem(dev, dev)
            self.cb_port.setItemData(self.cb_port.count() - 1, desc, Qt.ToolTipRole)

    def toggle_serial(self):
        if not serial_link.HAVE_SERIAL:
            return
        if self.link.connected:
            self.link.close()
            self.btn_conn.setText("Connect")
            self.console.appendPlainText("-- disconnected")
            return
        try:
            self.link.open(self.cb_port.currentText().strip())
            self.btn_conn.setText("Disconnect")
            self.console.appendPlainText("-- connected")
        except Exception as e:
            self.console.appendPlainText(f"-- cannot open port: {e}")

    def send_gains(self, save):
        if not self.link.connected:
            self.console.appendPlainText("-- not connected")
            return
        for ln in self.link.send_params(self.sim.ctrl, save):
            self.console.appendPlainText("> " + ln)

    def on_link_timer(self):
        for ln in self.link.read_lines():
            self.console.appendPlainText(ln)
            if "=" in ln and not ln.startswith(("loop", "tilt")):          # reply of `get`: adopt the robot's gains
                n, _, v = ln.partition("=")
                if n in serial_link.FIRMWARE_PARAMS:
                    try:
                        attr, s = serial_link.FIRMWARE_PARAMS[n]
                        setattr(self.sim.ctrl, attr, float(v) / s)
                        self.sim.apply_params()
                        self.update_param_rows(baseline=False)
                    except ValueError:
                        pass

    # ------------------------------------------------------------------ close
    def closeEvent(self, e):
        try:
            profiles.save_profile(profiles.LAST, self.sim.ctrl, self.sim.pp, "auto-saved on exit")
        except Exception:
            pass
        self.link.close()
        e.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    apply_dark_theme(app)
    w = MainWindow()
    w.show()
    sys.exit(app.exec_())
