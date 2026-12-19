"""Robot geometry and FORWARD kinematics (always available, no IK needed).

Frames and conventions (docs/ARCHITECTURE.md):
  * Origin on the table at the base rotation axis. Z up. X = arm direction
    when the base servo is at `base_center_deg`.
  * base angle  theta_b = base_sign * (servo_deg - base_center_deg)
  * shoulder    theta_s = upper-arm angle above the horizontal (pot, degrees)
  * elbow       parallelogram arm: phi = forearm angle above the horizontal (pot)
                serial arm:        q2  = forearm angle relative to the upper arm
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

from .config import Config

Vec3 = Tuple[float, float, float]


@dataclass
class ArmPose:
    """Joint-space pose, in the units used by the firmware."""
    base_servo_deg: float
    shoulder_deg: float
    elbow_deg: float
    grip_servo_deg: float


@dataclass
class ArmPoints:
    """Cartesian points of the arm (mm) plus the planar (r, z) version for drawing."""
    base_angle: float           # rad
    shoulder: Vec3
    elbow: Vec3
    wrist: Vec3
    tool: Vec3
    planar: dict                # name -> (r, z)


def base_angle_rad(cfg: Config, base_servo_deg: float) -> float:
    return math.radians(cfg.base_sign * (base_servo_deg - cfg.base_center_deg))


def base_servo_from_angle(cfg: Config, theta_b: float) -> float:
    return cfg.base_center_deg + cfg.base_sign * math.degrees(theta_b)


def forearm_abs_deg(cfg: Config, shoulder_deg: float, elbow_deg: float) -> float:
    """Forearm angle above the horizontal, whatever the elbow convention."""
    return elbow_deg if cfg.geometry.parallelogram else shoulder_deg + elbow_deg


def planar_points(cfg: Config, shoulder_deg: float, elbow_deg: float) -> dict:
    g = cfg.geometry
    ts = math.radians(shoulder_deg)
    phi = math.radians(forearm_abs_deg(cfg, shoulder_deg, elbow_deg))
    sh = (g.shoulder_offset, g.base_height)
    el = (sh[0] + g.upper_arm * math.cos(ts), sh[1] + g.upper_arm * math.sin(ts))
    wr = (el[0] + g.forearm * math.cos(phi), el[1] + g.forearm * math.sin(phi))
    if g.parallelogram:          # gripper kept level by the linkage
        tool = (wr[0] + g.tool_x, wr[1] + g.tool_z)
    else:                        # gripper fixed to the forearm
        tool = (wr[0] + g.tool_x * math.cos(phi) - g.tool_z * math.sin(phi),
                wr[1] + g.tool_x * math.sin(phi) + g.tool_z * math.cos(phi))
    return {"base": (0.0, 0.0), "shoulder": sh, "elbow": el, "wrist": wr, "tool": tool}


def forward(cfg: Config, base_servo_deg: float, shoulder_deg: float, elbow_deg: float) -> ArmPoints:
    tb = base_angle_rad(cfg, base_servo_deg)
    pl = planar_points(cfg, shoulder_deg, elbow_deg)

    def to3(p):
        r, z = p
        return (r * math.cos(tb), r * math.sin(tb), z)

    return ArmPoints(tb, to3(pl["shoulder"]), to3(pl["elbow"]), to3(pl["wrist"]), to3(pl["tool"]), pl)


def tool_position(cfg: Config, base_servo_deg: float, shoulder_deg: float, elbow_deg: float) -> Vec3:
    return forward(cfg, base_servo_deg, shoulder_deg, elbow_deg).tool


def interlink_deg(cfg: Config, shoulder_deg: float, elbow_deg: float) -> float:
    """Angle between upper arm and forearm as the linkage sees it (shoulder - forearm_abs)."""
    return shoulder_deg - forearm_abs_deg(cfg, shoulder_deg, elbow_deg)


def grip_opening(cfg: Config, grip_servo_deg: float) -> float:
    """0 = closed, 1 = fully open."""
    o, c = cfg.grip_open_deg, cfg.grip_closed_deg
    if c == o:
        return 0.0
    return max(0.0, min(1.0, (c - grip_servo_deg) / (c - o)))
