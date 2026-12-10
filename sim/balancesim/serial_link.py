"""Optional link to the real robot's serial console (src/main.cpp: `kp=9.5`, `get`, `save`, `arm`, `stop`)."""
from __future__ import annotations

try:
    import serial
    import serial.tools.list_ports as list_ports
    HAVE_SERIAL = True
except Exception:          # pyserial not installed
    serial = None
    list_ports = None
    HAVE_SERIAL = False

from .core import DEG

# firmware name -> (Params attribute, scale from simulator value to firmware value)
FIRMWARE_PARAMS = {
    "kp": ("kp", 1.0), "kd": ("kd", 1.0), "ki": ("ki", 1.0),
    "kvp": ("kvp", 1.0), "kvi": ("kvi", 1.0), "kyp": ("kyp", 1.0), "kyi": ("kyi", 1.0),
    "kBemf": ("kBemf", 1.0), "trim": ("trimAngle", 1.0),      # trim is in rad in both
    "gyroLp": ("gyroLpHz", 1.0), "speedLp": ("speedLpHz", 1.0), "vSlew": ("vRefSlew", 1.0),
    "tiltMax": ("thetaRefMax", 1.0),                          # rad
}


def ports():
    if not HAVE_SERIAL:
        return []
    return [(p.device, p.description) for p in list_ports.comports()]


class RobotLink:
    def __init__(self):
        self.ser = None
        self.buf = b""

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port, baud=115200):
        self.close()
        self.ser = serial.Serial(port, baud, timeout=0)
        self.buf = b""

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send(self, line):
        if self.connected:
            self.ser.write((line.strip() + "\n").encode())

    def read_lines(self):
        if not self.connected:
            return []
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        lines = []
        while b"\n" in self.buf:
            ln, self.buf = self.buf.split(b"\n", 1)
            lines.append(ln.decode("utf-8", "replace").rstrip("\r"))
        return lines

    def send_params(self, ctrl, save=False):
        sent = []
        for name, (attr, scale) in FIRMWARE_PARAMS.items():
            line = f"{name}={getattr(ctrl, attr) * scale:.5f}"
            self.send(line)
            sent.append(line)
        if save:
            self.send("save")
            sent.append("save")
        return sent
