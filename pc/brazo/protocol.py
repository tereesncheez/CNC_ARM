"""Text protocol between the PC and the Arduino (docs/PROTOCOL.md).

One command per line, comma separated, 115200 baud.  Pure functions only:
no I/O here, so the protocol can be unit-tested.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional

MODE_MANUAL_LOCAL = 0
MODE_MANUAL_PC = 1
MODE_AUTO = 2
# 23 Nov: only TWO modes for the user. MODE_AUTO is not a separate mode any
# more: it is "the PC is moving the arm to a point" inside KEYBOARD mode.
MODE_NAMES = {MODE_MANUAL_LOCAL: "JOYSTICKS mode (PC blocked)",
              MODE_MANUAL_PC: "KEYBOARD mode (joysticks blocked)",
              MODE_AUTO: "KEYBOARD mode - moving to a point"}

FL_ESTOP, FL_LOCAL_JOY_OK, FL_SH_FEEDBACK, FL_EL_FEEDBACK, FL_AUTO_REACHED, FL_FINE = 1, 2, 4, 8, 16, 32
FAULT_NAMES = {
    0x01: "PC link lost",
    0x02: "shoulder pot out of range",
    0x04: "elbow pot out of range",
    0x08: "shoulder stall",
    0x10: "elbow stall",
    0x20: "e-stop button / controller cable",
    0x40: "no Arduino joysticks",
}

BTN_GRIP_TOGGLE = 0x01
BTN_FINE = 0x02


# ----------------------------------------------------------------- encode
def _clip_axis(v: float) -> int:
    return int(round(max(-1.0, min(1.0, v)) * 1000))


def cmd_heartbeat() -> str:
    return "H\n"


def cmd_mode(mode: int) -> str:
    return f"M,{int(mode)}\n"


def cmd_axes(axes, buttons: int = 0) -> str:
    a = [_clip_axis(v) for v in axes]
    return f"J,{a[0]},{a[1]},{a[2]},{a[3]},{int(buttons)}\n"


def cmd_target(base: float, shoulder: float, elbow: float, grip: float) -> str:
    return f"T,{base:.1f},{shoulder:.1f},{elbow:.1f},{grip:.1f}\n"


def cmd_estop() -> str:
    return "E\n"


def cmd_reset() -> str:
    return "R\n"


def cmd_gains(joint: int, kp: float, ki: float, kd: float) -> str:
    return f"G,{joint},{kp:.3f},{ki:.3f},{kd:.3f}\n"


def cmd_query_config() -> str:
    return "?\n"


# ----------------------------------------------------------------- decode
@dataclass
class Telemetry:
    ms: int
    mode: int
    flags: int
    faults: int
    axes: List[float]
    base_deg: float
    grip_deg: float
    sh_raw: Optional[int]
    sh_deg: Optional[float]
    sh_tgt: Optional[float]
    sh_pwm: int
    el_raw: Optional[int]
    el_deg: Optional[float]
    el_tgt: Optional[float]
    el_pwm: int

    @property
    def estop(self) -> bool:
        return bool(self.flags & FL_ESTOP)

    def fault_list(self) -> List[str]:
        return [n for bit, n in FAULT_NAMES.items() if self.faults & bit]


def _f(s: str) -> Optional[float]:
    v = float(s)
    return None if math.isnan(v) else v


def parse_line(line: str):
    """Return ('S', Telemetry) | ('C', dict) | ('I', text) | ('!', text) | ('?', raw)."""
    line = line.strip()
    if not line:
        return None
    kind, _, rest = line.partition(",")
    try:
        if kind == "S":
            p = rest.split(",")
            if len(p) != 18:
                return ("?", line)
            sh_raw, el_raw = int(p[10]), int(p[14])
            return ("S", Telemetry(
                ms=int(p[0]), mode=int(p[1]), flags=int(p[2]), faults=int(p[3]),
                axes=[int(x) / 1000.0 for x in p[4:8]],
                base_deg=float(p[8]), grip_deg=float(p[9]),
                sh_raw=None if sh_raw < 0 else sh_raw, sh_deg=_f(p[11]), sh_tgt=_f(p[12]), sh_pwm=int(p[13]),
                el_raw=None if el_raw < 0 else el_raw, el_deg=_f(p[15]), el_tgt=_f(p[16]), el_pwm=int(p[17])))
        if kind == "C":
            p = rest.split(",")
            keys = ["base_min", "base_max", "sh_min", "sh_max", "el_min", "el_max", "grip_min", "grip_max",
                    "sh_fb", "el_fb", "parallelogram", "il_min", "il_max", "grip_open", "grip_closed"]
            if len(p) != len(keys):
                return ("?", line)
            d = {k: float(v) for k, v in zip(keys, p)}
            for k in ("sh_fb", "el_fb", "parallelogram"):
                d[k] = bool(int(d[k]))
            return ("C", d)
        if kind in ("I", "!"):
            return (kind, rest)
    except ValueError:
        pass
    return ("?", line)


def format_status(ms, mode, flags, faults, axes, base, grip, sh, el) -> str:
    """Build an 'S' line exactly like the firmware (used by tools/fake_board.py and tests).
    sh / el = (raw or None, deg or None, target or None, pwm)."""
    def num(v):
        return "nan" if v is None else f"{v:.1f}"
    parts = [str(int(ms)), str(mode), str(flags), str(faults)] + [str(int(1000 * a)) for a in axes]
    parts += [f"{base:.1f}", f"{grip:.1f}"]
    for raw, deg, tgt, pwm in (sh, el):
        parts += [str(-1 if raw is None else int(raw)), num(deg), num(tgt), str(int(pwm))]
    return "S," + ",".join(parts) + "\n"
