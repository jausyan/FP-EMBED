"""OpenGL 3D view (pyqtgraph) of the real chassis STL, moving with the simulated physics."""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PyQt5 import QtGui

from . import model3d as m3

SHADER = "shaded"
CELL = 0.1
NCELL = 60


def _qmat(m):
    return QtGui.QMatrix4x4(*[float(x) for x in m.ravel()])


def _items(view, parts, shader):
    """one GLMeshItem per colour group (per-face colours are unreliable on some GL drivers)"""
    groups = {}
    for p in parts:
        groups.setdefault(p.color, []).append(p.tris)
    out = []
    for col, lst in groups.items():
        md = gl.MeshData(vertexes=np.concatenate(lst))
        it = gl.GLMeshItem(meshdata=md, smooth=False, shader=shader, color=col, computeNormals=True)
        view.addItem(it)
        out.append(it)
    return out


class RobotView(gl.GLViewWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setBackgroundColor((22, 26, 32))
        self.setCameraPosition(distance=0.65, elevation=18, azimuth=-60)
        self.opts["fov"] = 40
        self.mode = "follow"
        self.trail_on = True
        self.trail = []
        self._build_floor()
        self.body = _items(self, m3.build_static("body"), SHADER)
        self.wheelL = _items(self, m3.build_wheel(+1), SHADER)
        self.wheelR = _items(self, m3.build_wheel(-1), SHADER)
        self.trail_item = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=(1.0, 0.8, 0.2, 0.9), width=2, antialias=True)
        self.addItem(self.trail_item)
        # direction arrow on the floor (heading)
        self.arrow = gl.GLLinePlotItem(pos=np.array([[0, 0, 0.002], [0.12, 0, 0.002]]), color=(0.3, 1.0, 0.5, 1), width=3)
        self.addItem(self.arrow)
        self.set_pose(0, 0, 0, 0, 0, 0)

    def _build_floor(self):
        n = NCELL
        h = n * CELL / 2
        even, odd = [], []
        for i in range(n):
            for j in range(n):
                x0, y0 = -h + i * CELL, -h + j * CELL
                a, b, c, d = (x0, y0, 0), (x0 + CELL, y0, 0), (x0 + CELL, y0 + CELL, 0), (x0, y0 + CELL, 0)
                (even if (i + j) % 2 == 0 else odd).extend([(a, b, c), (a, c, d)])
        self.floor = []
        for tris, col in ((even, (0.34, 0.37, 0.42, 1)), (odd, (0.26, 0.29, 0.34, 1))):
            it = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=np.array(tris, dtype=np.float32)), smooth=False,
                               shader=None, color=col, glOptions="opaque")
            self.addItem(it)
            self.floor.append(it)

    def set_pose(self, px, py, yaw, theta, wl, wr, r=0.0325):
        for items, mat in ((self.body, m3.robot_pose(px, py, yaw, theta, r)), (self.wheelL, m3.wheel_pose(px, py, yaw, wl, r)),
                           (self.wheelR, m3.wheel_pose(px, py, yaw, wr, r))):
            q = _qmat(mat)
            for it in items:
                it.setTransform(q)
        # endless floor: snap to the checker period so it looks static while the robot moves over it
        per = 2 * CELL
        for f in self.floor:
            f.resetTransform()
            f.translate(round(px / per) * per, round(py / per) * per, 0)
        self.arrow.resetTransform()
        self.arrow.rotate(math.degrees(yaw), 0, 0, 1)
        self.arrow.translate(px, py, 0)
        if self.trail_on:
            if not self.trail or (px - self.trail[-1][0]) ** 2 + (py - self.trail[-1][1]) ** 2 > 4e-6:
                self.trail.append((px, py, 0.001))
                if len(self.trail) > 4000:
                    del self.trail[:500]
                if len(self.trail) > 1:
                    self.trail_item.setData(pos=np.array(self.trail, dtype=np.float32))
        if self.mode != "free":
            self.opts["center"] = pg.Vector(px, py, 0.07)
        self.update()

    def clear_trail(self):
        self.trail = []
        self.trail_item.setData(pos=np.zeros((2, 3), dtype=np.float32))

    def set_trail(self, on):
        self.trail_on = on
        self.trail_item.setVisible(on)

    def set_mode(self, mode):
        self.mode = mode
        if mode == "follow":
            self.setCameraPosition(distance=0.65, elevation=18, azimuth=-60)
        elif mode == "side":
            self.setCameraPosition(distance=0.7, elevation=0, azimuth=-90)
        elif mode == "front":
            self.setCameraPosition(distance=0.7, elevation=5, azimuth=0)
        elif mode == "top":
            self.setCameraPosition(distance=1.0, elevation=89, azimuth=-90)
