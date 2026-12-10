"""3D robot model: the printed chassis STL from cad/stl + procedural wheels, motors, board, battery."""
from __future__ import annotations

import math
import os
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "cad", "stl"))
MM = 1e-3

# dimensions (mm) from cad/generate_chassis.py
MOTOR_D, MOTOR_LEN, MID_GAP, TAIL_LEN, TAIL_D, GEAR_LEN = 25.0, 63.0, 6.0, 8.7, 28.0, 19.0
FIN_IN = (2 * MOTOR_LEN + MID_GAP) / 2.0
FIN_OUT = FIN_IN + 3.0
WHEEL_D, WHEEL_W, WHEEL_GAP = 65.0, 26.0, 1.5
BOARD_X, BOARD_Y, BOARD_T = 70.0, 90.0, 1.6
ZB, ADAPT_T, STANDOFF_H, ZT, PLATE_T = 45.0, 2.4, 4.0, 95.0, 2.4
BOARD_Z = ZB + ADAPT_T + STANDOFF_H
BATT = (41.0, 78.0, 20.0)


def load_stl(path):
    """binary or ASCII STL -> (n,3,3) float32 triangles (units as in the file)"""
    with open(path, "rb") as f:
        data = f.read()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = []
        for line in data.decode("ascii", "ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                v.append([float(x) for x in line.split()[1:4]])
        return np.array(v, dtype=np.float32).reshape(-1, 3, 3)
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].astype(np.float32)


def box(x0, x1, y0, y1, z0, z1):
    c = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], dtype=np.float32)
    idx = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
           (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(idx)]


def cylinder_y(y0, y1, r, cx=0.0, cz=0.0, seg=48, caps=True):
    """cylinder with its axis along y. Returns triangles (n,3,3) and, per triangle, the angular index."""
    a = np.linspace(0, 2 * math.pi, seg, endpoint=False)
    a2 = np.roll(a, -1)
    tris, ang = [], []
    for i in range(seg):
        p0 = (cx + r * math.cos(a[i]), y0, cz + r * math.sin(a[i]))
        p1 = (cx + r * math.cos(a2[i]), y0, cz + r * math.sin(a2[i]))
        q0, q1 = (p0[0], y1, p0[2]), (p1[0], y1, p1[2])
        tris += [(p0, p1, q1), (p0, q1, q0)]
        ang += [i, i]
        if caps:
            tris += [((cx, y0, cz), p1, p0), ((cx, y1, cz), q0, q1)]
            ang += [i, i]
    return np.array(tris, dtype=np.float32), np.array(ang)


def _shade(color, k):
    return (color[0] * k, color[1] * k, color[2] * k, 1.0)


class Part:
    def __init__(self, tris_m, color, name):
        self.tris = np.ascontiguousarray(tris_m, dtype=np.float32)   # metres
        self.color = tuple(color)       # uniform RGBA (one GL item per colour: robust across GL drivers)
        self.name = name


def build_wheel(side):
    """wheel on `side` (+1 = left/+y, -1 = right): tyre, hub and spokes (one spoke orange so the rotation is visible)"""
    yc = side * (FIN_OUT + WHEEL_GAP + WHEEL_W / 2)
    y0, y1 = yc - WHEEL_W / 2, yc + WHEEL_W / 2
    tyre, _ = cylinder_y(y0, y1, WHEEL_D / 2, seg=60)
    ys = y1 + 0.05 if side > 0 else y0 - 0.05
    hub, _ = cylinder_y(ys - 0.2, ys + 0.2, 10, seg=24)
    spokes, mark = [], []
    for k in range(5):
        a = k * 2 * math.pi / 5
        c, s_ = math.cos(a), math.sin(a)
        L, w = 28.0, 3.5
        pts = np.array([[-w, 0], [w, 0], [w, L], [-w, L]], dtype=float) @ np.array([[c, -s_], [s_, c]]).T
        v = [(p[0], ys, p[1]) for p in pts]
        tri = np.array([(v[0], v[1], v[2]), (v[0], v[2], v[3])], dtype=np.float32)
        (mark if k == 0 else spokes).append(tri)
    nm = "wheel_L" if side > 0 else "wheel_R"
    return [Part(tyre * MM, (0.10, 0.10, 0.11, 1), nm), Part(np.concatenate([hub] + spokes) * MM, (0.80, 0.80, 0.84, 1), nm),
            Part(np.concatenate(mark) * MM, (0.95, 0.35, 0.10, 1), nm)]


def build_static(name):
    """returns Part list for the body (chassis frame). Wheels are separate."""
    parts = []
    stl = os.path.join(STL_DIR, "assembly_preview.stl")
    if os.path.exists(stl):
        t = load_stl(stl) * MM
        parts.append(Part(t, (0.93, 0.62, 0.20, 1), "chassis"))
    for s in (1, -1):
        yo = s * (FIN_IN - (MOTOR_LEN - TAIL_LEN) / 2 + 0)       # not used for geometry, only symmetric placement
        # can (from the gearbox face inward to the tail), tail (encoder PCB), gearbox
        y_face = s * FIN_IN
        y_can_end = s * (FIN_IN - (MOTOR_LEN - TAIL_LEN))
        y_tail_end = s * (FIN_IN - MOTOR_LEN)
        for (ya, yb, r, col) in ((y_face, y_can_end, MOTOR_D / 2 - 0.3, (0.65, 0.66, 0.70, 1)),
                                 (y_can_end, y_tail_end, TAIL_D / 2, (0.12, 0.35, 0.18, 1)),
                                 (y_face, s * (FIN_IN - GEAR_LEN), MOTOR_D / 2, (0.80, 0.72, 0.30, 1))):
            lo, hi = sorted((ya, yb))
            t, _ = cylinder_y(lo, hi, r, seg=32)
            parts.append(Part(t * MM, col, "motor"))
    comp = [
        ("perfboard", box(-BOARD_X / 2, BOARD_X / 2, -BOARD_Y / 2, BOARD_Y / 2, BOARD_Z, BOARD_Z + BOARD_T), (0.15, 0.55, 0.30, 1)),
        ("esp32", box(-14, 14, -26, 26, BOARD_Z + BOARD_T, BOARD_Z + BOARD_T + 12), (0.08, 0.08, 0.10, 1)),
        ("l298", box(-18, -4, -42, -14, BOARD_Z + BOARD_T, BOARD_Z + BOARD_T + 22), (0.75, 0.10, 0.10, 1)),
        ("imu", box(10, 22, -6, 6, BOARD_Z + BOARD_T, BOARD_Z + BOARD_T + 3), (0.10, 0.25, 0.75, 1)),
        ("battery", box(-BATT[0] / 2, BATT[0] / 2, -BATT[1] / 2, BATT[1] / 2, ZT + PLATE_T, ZT + PLATE_T + BATT[2]), (0.20, 0.30, 0.85, 1)),
    ]
    for n, t, c in comp:
        parts.append(Part(t * MM, c, n))
    return parts


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]], dtype=float)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def trans(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def robot_pose(px, py, yaw, theta, wheel_r=0.0325):
    """world transform of the chassis: axle centre at (px, py, r), yaw about z, pitch about y (forward lean +)"""
    return trans(px, py, wheel_r) @ rot_z(yaw) @ rot_y(theta)


def wheel_pose(px, py, yaw, wheel_angle, wheel_r=0.0325):
    return trans(px, py, wheel_r) @ rot_z(yaw) @ rot_y(wheel_angle)
