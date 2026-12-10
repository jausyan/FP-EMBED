#!/usr/bin/env python3
"""Apply this flash bundle to the firmware (standard library only).

  python3 apply_tune.py              copy tuned.h into src/control/tuned.h and check src/config.h
  python3 apply_tune.py --flash      ... and run `pio run -e balance -t upload`
  python3 apply_tune.py --check      only compare config.h with robot_tune.json
  python3 apply_tune.py --serial /dev/ttyUSB0   send `reset` to the robot (clears saved flash gains), then power-cycle it
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def find_root():
    d = HERE
    for _ in range(6):
        if os.path.isfile(os.path.join(d, "platformio.ini")) and os.path.isdir(os.path.join(d, "src")):
            return d
        d = os.path.dirname(d)
    sys.exit("cannot find the firmware root (platformio.ini + src/) above " + HERE)


def check_config(root, data):
    text = open(os.path.join(root, "src", "config.h")).read()
    ok = True
    for key, want in data["config_h_expectations"].items():
        m = re.search(r"constexpr\s+\w+\s+" + key + r"\s*=\s*([-0-9.eE+]+)f?", text)
        if not m:
            print(f"  ?  {key}: not found in config.h (expected {want:g})")
            continue
        have = float(m.group(1))
        same = abs(have - want) <= 1e-6 + 0.01 * abs(want)
        ok &= same
        print(f"  {'ok' if same else 'MISMATCH':8s} {key}: config.h={have:g}  bundle={want:g}")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flash", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--serial", metavar="PORT")
    a = ap.parse_args()
    data = json.load(open(os.path.join(HERE, "robot_tune.json")))
    root = find_root()
    print(f"bundle {data['name']}  ({data['plant_status']})\nfirmware root {root}")
    print("config.h check:")
    ok = check_config(root, data)
    if a.serial:
        import serial, time
        with serial.Serial(a.serial, 115200, timeout=1) as s:
            s.write(b"reset\n"); time.sleep(0.5)
            print(s.read(200).decode(errors="replace"))
        print("saved gains cleared: power-cycle the robot so it boots with tuned.h")
        return
    if a.check:
        sys.exit(0 if ok else 1)
    dst = os.path.join(root, "src", "control", "tuned.h")
    if os.path.exists(dst):
        shutil.copyfile(dst, dst + ".bak")
    shutil.copyfile(os.path.join(HERE, "tuned.h"), dst)
    print("wrote", dst, "(previous kept as tuned.h.bak)")
    if not ok:
        print("!! config.h does not match the bundle: fix it before flashing")
    print("NOTE: gains saved in the robot's flash override tuned.h. Send `reset` on the console (or use --serial PORT) and power-cycle.")
    if a.flash:
        if not ok:
            sys.exit("not flashing because of the config.h mismatch")
        sys.exit(subprocess.call(["pio", "run", "-e", "balance", "-t", "upload"], cwd=root))
    print("next:  pio run -e balance -t upload")


if __name__ == "__main__":
    main()
