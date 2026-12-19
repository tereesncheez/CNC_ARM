"""Safety checks for the dashboard (23 Nov 2026).

1. check_pose():  is the pose reported by the pots believable?  If not, the GUI
   shows an ERROR instead of drawing an arm that does not exist (e.g. a pot with
   a loose wire reads 0 or ~1023 and the drawing goes crazy).
2. plan_path():   the path the arm will follow when the PC sends it to a point
   (IK or a recorded point), drawn BEFORE the move so you can see it.

Pure functions, no pygame: easy to test.
"""
from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

from . import kinematics as K
from .config import Config

Pose = Tuple[float, float, float]          # (base servo deg, shoulder deg, elbow deg)


# ===================================================================== 1. pose
def pot_error(cfg: Config, name: str, raw: Optional[int]) -> Optional[str]:
    """Error text if this pot reading means 'badly connected', else None."""
    c = cfg.checks
    if raw is None:
        return f"{name.upper()} POT: no reading"
    if raw <= c.pot_bad_low:
        return f"{name.upper()} POT BADLY CONNECTED: reads {raw} (~0). Check its 5V / signal wire"
    if raw >= c.pot_bad_high:
        return f"{name.upper()} POT BADLY CONNECTED: reads {raw} (~1023). Check its GND wire"
    return None


def check_pose(cfg: Config, sh_raw, el_raw, sh_deg, el_deg, base_deg=90.0,
               board_faults: Sequence[str] = (), check_raw: bool = True) -> List[str]:
    """List of reasons why this pose must NOT be drawn / used. Empty list = pose OK."""
    errs: List[str] = []
    if check_raw:
        for name, raw in (("shoulder", sh_raw), ("elbow", el_raw)):
            e = pot_error(cfg, name, raw)
            if e:
                errs.append(e)
    for f in board_faults:
        if "pot" in f and not any(f.split()[0].upper() in e for e in errs):
            errs.append("board reports: " + f)
    if errs:
        return errs
    if sh_deg is None or el_deg is None:
        return ["no angle from the pots"]

    c = cfg.checks
    m = c.angle_margin_deg
    for name, deg, j in (("shoulder", sh_deg, cfg.shoulder), ("elbow", el_deg, cfg.elbow)):
        if not (j.min_deg - m <= deg <= j.max_deg + m):
            errs.append(f"{name} angle {deg:.0f} deg is impossible (allowed {j.min_deg:.0f}..{j.max_deg:.0f}): "
                        f"check the pot calibration in the .ino")
    if errs:
        return errs
    g = cfg.geometry
    if g.parallelogram:
        il = K.interlink_deg(cfg, sh_deg, el_deg)
        if not (0.0 <= il <= 180.0):
            errs.append(f"angle between arm and forearm {il:.0f} deg is impossible: check calibration")
    pts = K.planar_points(cfg, sh_deg, el_deg)
    for k in ("elbow", "wrist", "tool"):
        if pts[k][1] < -c.table_margin_mm:
            errs.append(f"{k} would be {-pts[k][1]:.0f} mm UNDER the table: check calibration")
            break
    return errs


# ===================================================================== 2. path
def plan_path(cfg: Config, start: Pose, goal: Pose, step_s: float = 0.05) -> List[Pose]:
    """Poses the arm goes through from start to goal.

    Like the firmware: every joint moves at its OWN speed and stops when it
    arrives (they do not finish at the same time). The base servo is fast, the
    DC motors are slower. Speeds: config 'checks' (path_*_dps). Approximate."""
    c = cfg.checks
    speeds = (c.path_base_dps, c.path_sh_dps, c.path_el_dps)
    times = [abs(g - s) / max(v, 1e-3) for s, g, v in zip(start, goal, speeds)]
    T = max(times)
    if T <= 0:
        return [tuple(start), tuple(goal)]
    n = max(2, min(200, int(T / step_s) + 1))
    out = []
    for i in range(n + 1):
        t = T * i / n
        p = []
        for s, g, ti in zip(start, goal, times):
            p.append(g if ti <= 0 or t >= ti else s + (g - s) * t / ti)
        out.append(tuple(p))
    return out


def plan_route(cfg: Config, start: Pose, goals: Sequence[Pose]) -> List[List[Pose]]:
    """One path per segment: start -> goals[0] -> goals[1] -> ..."""
    segs, cur = [], tuple(start)
    for g in goals:
        segs.append(plan_path(cfg, cur, tuple(g)))
        cur = tuple(g)
    return segs


def path_problems(cfg: Config, poses: Sequence[Pose]) -> List[str]:
    """Warnings for a planned path (the table, the parallelogram)."""
    probs = []
    g = cfg.geometry
    c = cfg.checks
    low = None
    for b, s, e in poses:
        pts = K.planar_points(cfg, s, e)
        z = min(pts["elbow"][1], pts["wrist"][1], pts["tool"][1])
        low = z if low is None else min(low, z)
        if g.parallelogram:
            il = K.interlink_deg(cfg, s, e)
            if not (g.interlink_min_deg - 1 <= il <= g.interlink_max_deg + 1):
                if not any("forearm" in p for p in probs):
                    probs.append(f"on the way arm/forearm angle reaches {il:.0f} deg (limit "
                                 f"{g.interlink_min_deg:.0f}..{g.interlink_max_deg:.0f})")
    if low is not None and low < -c.table_margin_mm:
        probs.append(f"on the way the arm goes {-low:.0f} mm UNDER the table")
    return probs


def tool_points(cfg: Config, poses: Sequence[Pose]):
    """[(x, y, z)] of the gripper tip along the path (mm)."""
    return [K.tool_position(cfg, b, s, e) for b, s, e in poses]
