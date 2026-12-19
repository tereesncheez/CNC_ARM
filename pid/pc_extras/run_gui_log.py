#!/usr/bin/env python3
"""run_gui_log.py - the SAME dashboard as run_gui.py, plus a CSV log of all the telemetry.

Copy this file next to run_gui.py (folder pc/) and start it instead:
    python run_gui_log.py
Nothing in pc/brazo/ is modified: the logger is attached at start-up.

Every S line from the board (20 Hz) is appended to pc/logs/telemetry_<date>.csv:
time, mode, both joints (raw counts, angle, AUTO target, PWM), base and gripper.
Use it to document IK moves, Play sequences and the cube-stacking demo with REAL
desired-vs-actual data (e.g. the payload test of the PID report).
"""
import csv
import datetime as dt
import os

from brazo import robot as R
from brazo.app import main

LOGDIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
os.makedirs(LOGDIR, exist_ok=True)
_path = os.path.join(LOGDIR, "telemetry_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")
_file = open(_path, "w", newline="")
_w = csv.writer(_file)
_w.writerow(["board_ms", "mode", "flags", "faults", "base_deg", "grip_deg",
             "sh_raw", "sh_deg", "sh_target_deg", "sh_pwm", "el_raw", "el_deg", "el_target_deg", "el_pwm"])
_orig_apply = R.HardwareRobot._apply


def _apply_and_log(self, t):
    _orig_apply(self, t)
    _w.writerow([t.ms, t.mode, t.flags, t.faults, t.base_deg, t.grip_deg,
                 t.sh_raw, t.sh_deg, t.sh_tgt, t.sh_pwm, t.el_raw, t.el_deg, t.el_tgt, t.el_pwm])
    _file.flush()


R.HardwareRobot._apply = _apply_and_log

if __name__ == "__main__":
    print("Logging telemetry to", _path)
    try:
        main()
    finally:
        _file.close()
