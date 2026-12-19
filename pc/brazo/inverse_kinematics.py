"""OPTIONAL inverse kinematics module.

Nothing else in the package imports this file at module level: the GUI loads
it inside try/except, so manual control keeps working if it is deleted,
disabled (config.ik_enabled = False) or raises.

Model: rotating base + two-link planar arm (shoulder, elbow).  The gripper is
the 4th actuator but NOT a positioning degree of freedom.

  1. theta_b = atan2(y, x)                       (base)
  2. planar target (r', z') relative to the shoulder pivot, minus the tool offset
  3. law of cosines:  cos q2 = (r'^2 + z'^2 - L1^2 - L2^2) / (2 L1 L2)
  4. theta_s = atan2(z', r') - atan2(L2 sin q2, L1 + L2 cos q2)
  5. forearm angle phi = theta_s + q2
  6. convert to firmware joint units, check limits / singularities
  7. forward kinematics on the result -> position error (verification)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional

from . import kinematics as K
from .config import Config

SINGULAR_COS = math.cos(math.radians(8))   # |q2| < 8 deg or > 172 deg: arm almost straight / folded
BASE_AXIS_MM = 8.0            # target this close to the base axis: base angle undefined
VERIFY_TOL_MM = 0.5


@dataclass
class IKSolution:
    base_servo_deg: float
    shoulder_deg: float
    elbow_deg: float
    elbow_up: bool
    problems: List[str] = field(default_factory=list)   # limit violations (solution unusable)

    @property
    def valid(self) -> bool:
        return not self.problems


@dataclass
class IKResult:
    target: tuple
    reachable: bool                          # geometrically inside the workspace
    ok: bool                                 # reachable AND inside every joint limit AND verified
    solution: Optional[IKSolution] = None
    alternatives: List[IKSolution] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    fk_position: Optional[tuple] = None
    fk_error_mm: Optional[float] = None

    def summary(self) -> str:
        if self.ok:
            s = self.solution
            return (f"OK  base {s.base_servo_deg:.1f}  shoulder {s.shoulder_deg:.1f}  "
                    f"elbow {s.elbow_deg:.1f}  (FK error {self.fk_error_mm:.2f} mm)")
        return "NOT POSSIBLE: " + "; ".join(self.errors or ["unknown"])


def _check_limits(cfg: Config, sol: IKSolution) -> None:
    b, s, e = cfg.base, cfg.shoulder, cfg.elbow
    if not b.min_deg <= sol.base_servo_deg <= b.max_deg:
        sol.problems.append(f"base servo {sol.base_servo_deg:.1f} outside [{b.min_deg:.0f}, {b.max_deg:.0f}]")
    if not s.min_deg <= sol.shoulder_deg <= s.max_deg:
        sol.problems.append(f"shoulder {sol.shoulder_deg:.1f} outside [{s.min_deg:.0f}, {s.max_deg:.0f}]")
    if not e.min_deg <= sol.elbow_deg <= e.max_deg:
        sol.problems.append(f"elbow {sol.elbow_deg:.1f} outside [{e.min_deg:.0f}, {e.max_deg:.0f}]")
    if cfg.geometry.parallelogram:
        il = K.interlink_deg(cfg, sol.shoulder_deg, sol.elbow_deg)
        g = cfg.geometry
        if not g.interlink_min_deg <= il <= g.interlink_max_deg:
            sol.problems.append(f"angle between links {il:.1f} outside [{g.interlink_min_deg:.0f}, {g.interlink_max_deg:.0f}]")


def solve(cfg: Config, x: float, y: float, z: float,
          prefer_elbow_up: bool = True, current_base_servo: Optional[float] = None) -> IKResult:
    g = cfg.geometry
    res = IKResult(target=(x, y, z), reachable=False, ok=False)
    for name, v in (("X", x), ("Y", y), ("Z", z)):
        if not math.isfinite(v):
            res.errors.append(f"{name} is not a number")
            return res

    # ---- 1. base
    r_xy = math.hypot(x, y)
    if r_xy < BASE_AXIS_MM:
        res.warnings.append("target on the base axis (singular): base angle kept as it is")
        tb = K.base_angle_rad(cfg, current_base_servo if current_base_servo is not None else cfg.base_center_deg)
    else:
        tb = math.atan2(y, x)
    base_servo = K.base_servo_from_angle(cfg, tb)

    # ---- 2. planar target for the wrist pivot
    if g.parallelogram:
        rp = r_xy - g.shoulder_offset - g.tool_x
        zp = z - g.base_height - g.tool_z
        L1, L2 = g.upper_arm, g.forearm
        tool_angle_fix = 0.0
    else:
        # tool rigid with the forearm: fold it into an equivalent longer forearm
        L1 = g.upper_arm
        L2 = math.hypot(g.forearm + g.tool_x, g.tool_z)
        tool_angle_fix = math.atan2(g.tool_z, g.forearm + g.tool_x)
        rp = r_xy - g.shoulder_offset
        zp = z - g.base_height
    d2 = rp * rp + zp * zp
    d = math.sqrt(d2)

    # ---- 3. reachability
    c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if c2 > 1.0:
        res.errors.append(f"too far: needs {d:.0f} mm from the shoulder, max reach {L1 + L2:.0f} mm")
        return res
    if c2 < -1.0:
        res.errors.append(f"too close to the shoulder: {d:.0f} mm, min {abs(L1 - L2):.0f} mm")
        return res
    res.reachable = True
    if abs(c2) > SINGULAR_COS:
        res.warnings.append("near a singularity (arm almost fully stretched or folded): small errors become large")

    # ---- 4/5. both elbow solutions
    sols = []
    for sign in (-1.0, 1.0):                    # q2 < 0 -> elbow above the wrist line ("elbow up")
        q2e = sign * math.acos(max(-1.0, min(1.0, c2)))
        ts = math.atan2(zp, rp) - math.atan2(L2 * math.sin(q2e), L1 + L2 * math.cos(q2e))
        q2 = q2e - tool_angle_fix               # real forearm relative angle (serial: tool line != forearm)
        phi = ts + q2                           # forearm angle above the horizontal
        sh_deg = math.degrees(ts)
        el_deg = math.degrees(phi) if g.parallelogram else math.degrees(q2)
        sol = IKSolution(base_servo, sh_deg, el_deg, elbow_up=(sign < 0))
        _check_limits(cfg, sol)
        sols.append(sol)

    sols.sort(key=lambda s: (not s.valid, s.elbow_up != prefer_elbow_up))
    best = sols[0]
    res.solution = best
    res.alternatives = sols[1:]

    # ---- 7. verification with forward kinematics
    fk = K.tool_position(cfg, best.base_servo_deg, best.shoulder_deg, best.elbow_deg)
    res.fk_position = fk
    if r_xy < BASE_AXIS_MM:
        err = math.dist((math.hypot(fk[0], fk[1]), fk[2]), (r_xy, z))
    else:
        err = math.dist(fk, (x, y, z))
    res.fk_error_mm = err
    if err > VERIFY_TOL_MM:
        res.errors.append(f"forward-kinematics check failed ({err:.2f} mm)")

    if not best.valid:
        res.errors.extend(best.problems)
    res.ok = best.valid and err <= VERIFY_TOL_MM
    return res
