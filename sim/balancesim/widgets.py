"""Small reusable Qt widgets: slider+spinbox parameter row, virtual joystick."""
from __future__ import annotations

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt


class ParamRow(QtWidgets.QWidget):
    """label | trackbar | spin box | revert.   Emits changed(key, value) while the slider moves (live tuning)."""
    changed = QtCore.pyqtSignal(str, float)

    def __init__(self, key, label, lo, hi, step, decimals, tip="", parent=None):
        super().__init__(parent)
        self.key, self.lo, self.hi, self.step, self.dec = key, lo, hi, step, decimals
        self.baseline = lo
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)
        self.lbl = QtWidgets.QLabel(label)
        self.lbl.setMinimumWidth(92)
        self.sl = QtWidgets.QSlider(Qt.Horizontal)
        self.sl.setRange(0, 2000)
        self.sp = QtWidgets.QDoubleSpinBox()
        self.sp.setDecimals(decimals)
        self.sp.setRange(lo - (hi - lo), hi * 4 if hi > 0 else hi + (hi - lo))   # typing may exceed the slider range
        self.sp.setSingleStep(step)
        self.sp.setKeyboardTracking(False)
        self.sp.setFixedWidth(84)
        self.rv = QtWidgets.QToolButton()
        self.rv.setText("↺")
        self.rv.setToolTip("revert to the loaded value")
        self.rv.setAutoRaise(True)
        for w in (self, self.lbl, self.sl, self.sp):
            w.setToolTip(tip)
        lay.addWidget(self.lbl)
        lay.addWidget(self.sl, 1)
        lay.addWidget(self.sp)
        lay.addWidget(self.rv)
        self.sl.valueChanged.connect(self._from_slider)
        self.sp.valueChanged.connect(self._from_spin)
        self.rv.clicked.connect(lambda: self.set_value(self.baseline, emit=True))

    def _to_slider(self, v):
        f = (v - self.lo) / (self.hi - self.lo) if self.hi > self.lo else 0
        return int(round(min(max(f, 0.0), 1.0) * 2000))

    def _from_slider(self, i):
        v = self.lo + (self.hi - self.lo) * i / 2000.0
        v = round(v / self.step) * self.step
        self.sp.blockSignals(True)
        self.sp.setValue(v)
        self.sp.blockSignals(False)
        self._mark(v)
        self.changed.emit(self.key, self.sp.value())

    def _from_spin(self, v):
        self.sl.blockSignals(True)
        self.sl.setValue(self._to_slider(v))
        self.sl.blockSignals(False)
        self._mark(v)
        self.changed.emit(self.key, v)

    def _mark(self, v):
        mod = abs(v - self.baseline) > 0.5 * 10 ** (-self.dec)
        self.lbl.setStyleSheet("color:#ffb347;font-weight:bold" if mod else "")

    def set_value(self, v, emit=False, as_baseline=False):
        self.sp.blockSignals(True); self.sl.blockSignals(True)
        self.sp.setValue(v)
        self.sl.setValue(self._to_slider(v))
        self.sp.blockSignals(False); self.sl.blockSignals(False)
        if as_baseline:
            self.baseline = v
        self._mark(v)
        if emit:
            self.changed.emit(self.key, v)

    def value(self):
        return self.sp.value()


class Joystick(QtWidgets.QWidget):
    """Touch-style virtual joystick like the phone panel: up/down = speed, left/right = turn. Spring-loaded."""
    moved = QtCore.pyqtSignal(float, float)       # x, y in [-1, 1]  (y up = +)
    released = QtCore.pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(150, 150)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.x = self.y = 0.0
        self.drag = False
        self.setToolTip("Drag: up/down = speed, left/right = turn.  Releases to centre.")

    def _geom(self):
        s = min(self.width(), self.height())
        return self.width() / 2, self.height() / 2, s / 2 - 8

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        cx, cy, R = self._geom()
        p.setPen(QtGui.QPen(QtGui.QColor("#555"), 2))
        p.setBrush(QtGui.QColor("#202428"))
        p.drawEllipse(QtCore.QPointF(cx, cy), R, R)
        p.setPen(QtGui.QPen(QtGui.QColor("#3a4048"), 1))
        p.drawLine(QtCore.QPointF(cx - R, cy), QtCore.QPointF(cx + R, cy))
        p.drawLine(QtCore.QPointF(cx, cy - R), QtCore.QPointF(cx, cy + R))
        p.setPen(QtGui.QColor("#778"))
        p.drawText(QtCore.QRectF(cx - 30, cy - R + 2, 60, 16), Qt.AlignCenter, "fwd")
        p.drawText(QtCore.QRectF(cx - 30, cy + R - 18, 60, 16), Qt.AlignCenter, "back")
        kx, ky = cx + self.x * R, cy - self.y * R
        p.setPen(Qt.NoPen)
        p.setBrush(QtGui.QColor("#4c9be8" if self.drag else "#39628f"))
        p.drawEllipse(QtCore.QPointF(kx, ky), 20, 20)

    def _set(self, pos):
        cx, cy, R = self._geom()
        dx, dy = (pos.x() - cx) / R, -(pos.y() - cy) / R
        n = (dx * dx + dy * dy) ** 0.5
        if n > 1:
            dx, dy = dx / n, dy / n
        self.x, self.y = dx, dy
        self.update()
        self.moved.emit(dx, dy)

    def mousePressEvent(self, e):
        self.drag = True
        self._set(e.pos())

    def mouseMoveEvent(self, e):
        if self.drag:
            self._set(e.pos())

    def mouseReleaseEvent(self, e):
        self.drag = False
        self.x = self.y = 0.0
        self.update()
        self.moved.emit(0.0, 0.0)
        self.released.emit()


def apply_dark_theme(app):
    app.setStyle("Fusion")
    pal = QtGui.QPalette()
    c = QtGui.QColor
    pal.setColor(QtGui.QPalette.Window, c(37, 40, 45))
    pal.setColor(QtGui.QPalette.WindowText, c(222, 224, 228))
    pal.setColor(QtGui.QPalette.Base, c(26, 28, 32))
    pal.setColor(QtGui.QPalette.AlternateBase, c(37, 40, 45))
    pal.setColor(QtGui.QPalette.ToolTipBase, c(50, 54, 60))
    pal.setColor(QtGui.QPalette.ToolTipText, c(230, 230, 230))
    pal.setColor(QtGui.QPalette.Text, c(222, 224, 228))
    pal.setColor(QtGui.QPalette.Button, c(50, 54, 60))
    pal.setColor(QtGui.QPalette.ButtonText, c(222, 224, 228))
    pal.setColor(QtGui.QPalette.Highlight, c(60, 120, 190))
    pal.setColor(QtGui.QPalette.HighlightedText, c(255, 255, 255))
    pal.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.Text, c(120, 120, 120))
    pal.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.ButtonText, c(120, 120, 120))
    app.setPalette(pal)
    app.setStyleSheet("QGroupBox{border:1px solid #444;border-radius:4px;margin-top:10px;padding-top:6px}"
                      "QGroupBox::title{subcontrol-origin:margin;left:8px;color:#9ab}"
                      "QToolTip{border:1px solid #666}")
