"""Configuration for the PC side (GUI, kinematics).

Defaults mirror firmware/brazo_cnc/config.h.  Every value can be overridden
without touching code by writing a JSON file (default: pc/arm_config.json),
e.g. {"geometry": {"upper_arm": 135.0}, "shoulder": {"max_deg": 140}}.

Values marked MEASURE are placeholders: the Easel drawings could not be opened
from the development environment, so measure your CNC parts and update them.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field, asdict, fields, is_dataclass
from typing import Optional


@dataclass
class Geometry:
    """Arm geometry in millimetres (see docs/ARCHITECTURE.md, 'Kinematic model')."""
    base_height: float = 90.0       # measured by Teresa 22 Nov: table -> shoulder pivot axis
    shoulder_offset: float = 30.0   # measured by Teresa 22 Nov: base rotation axis -> shoulder pivot, horizontal
    upper_arm: float = 120.0        # MEASURE: shoulder pivot -> elbow pivot (L1)
    forearm: float = 120.0          # MEASURE: elbow pivot -> wrist pivot (L2)
    tool_x: float = 45.0            # MEASURE: wrist pivot -> point between the gripper fingers, horizontal
    tool_z: float = -10.0           # MEASURE: same, vertical (negative = below the wrist pivot)
    # True  = MeArm/Easel style: both motors on the body, forearm driven through a
    #         parallelogram, so the elbow pot measures the FOREARM angle above the
    #         horizontal and the gripper stays level.
    # False = serial arm: the elbow pot measures the angle between upper arm and forearm.
    parallelogram: bool = True
    interlink_min_deg: float = 20.0   # parallelogram: shoulder - elbow must stay in [min, max]
    interlink_max_deg: float = 160.0


@dataclass
class ServoJoint:
    min_deg: float
    max_deg: float
    start_deg: float
    manual_rate: float       # deg/s at full stick deflection
    auto_rate: float         # deg/s in AUTO


@dataclass
class DCJoint:
    has_feedback: bool = True
    min_deg: float = 0.0
    max_deg: float = 90.0
    raw_a: int = 300
    deg_a: float = 0.0
    raw_b: int = 700
    deg_b: float = 90.0
    raw_min: int = 60
    raw_max: int = 960
    manual_min_pwm: int = 110
    manual_max_pwm: int = 255
    kp: float = 2.0
    ki: float = 0.0
    kd: float = 0.9
    auto_min_pwm: int = 80
    auto_max_pwm: int = 255
    tol_counts: int = 4

    def raw_to_deg(self, raw: float) -> float:
        return self.deg_a + (raw - self.raw_a) * (self.deg_b - self.deg_a) / (self.raw_b - self.raw_a)

    def deg_to_raw(self, deg: float) -> float:
        return self.raw_a + (deg - self.deg_a) * (self.raw_b - self.raw_a) / (self.deg_b - self.deg_a)


@dataclass
class Mapping:
    """Which stick axis drives which actuator. Axes: 0=LX 1=LY 2=RX 3=RY."""
    base: int = 0
    shoulder: int = 1
    gripper: int = 2
    elbow: int = 3
    invert: list = field(default_factory=lambda: [False, False, False, False])
    deadzone: float = 0.10
    fine_scale: float = 0.35


@dataclass
class Gamepad:
    """Pygame joystick axis numbers for a USB/Bluetooth pad (PS4/PS5/Xbox are similar)."""
    axis_lx: int = 0
    axis_ly: int = 1
    axis_rx: int = 3     # many pads: 2 or 3 (try the 'axes' readout in the GUI)
    axis_ry: int = 4     # many pads: 3 or 4
    invert_y: bool = True     # pads report "up" as negative
    button_grip_toggle: int = 0   # cross / A
    button_fine: int = 5          # R1 / RB
    button_estop: int = 1         # circle / B


@dataclass
class SerialCfg:
    baud: int = 115200
    heartbeat_s: float = 0.1
    axes_period_s: float = 1 / 30
    stale_telemetry_s: float = 0.6


@dataclass
class Plantilla:
    """Plantilla de cuadrícula del profesor (ver plantilla.py)."""
    cuadro_mm: float = 20.0   # lado de un cuadro en TU papel: 20 = PDF a tamaño real (A2), 10 = A4 ajustado
    espejo: bool = False      # True si la punta sale al lado contrario de la hoja


@dataclass
class Checks:
    """Safety checks of the GUI (seguridad.py), 23 Nov."""
    # pot reading that means "badly connected" (same numbers as POT_MAL_BAJO /
    # POT_MAL_ALTO in brazo_repo.ino): <= low (~0) or >= high (~1000+)
    pot_bad_low: int = 20
    pot_bad_high: int = 1000
    angle_margin_deg: float = 30.0   # angle further than this outside the limits = impossible pose
    table_margin_mm: float = 15.0    # a joint more than this under the table = impossible pose
    error_hold_s: float = 1.0        # keep a pot error on screen at least this long (loose wires flicker)
    # approximate joint speeds in AUTO, only to DRAW the planned path
    path_base_dps: float = 40.0      # base servo in IK / go to point: 1 deg every 25 ms (BASE_MS_GRADO_AUTO)
    path_sh_dps: float = 12.0        # half speed (AUTO_ON_MS / AUTO_OFF_MS pulses). MEASURE if the path looks wrong
    path_el_dps: float = 12.0


@dataclass
class Config:
    geometry: Geometry = field(default_factory=Geometry)
    base: ServoJoint = field(default_factory=lambda: ServoJoint(10.0, 170.0, 90.0, 60.0, 40.0))
    gripper: ServoJoint = field(default_factory=lambda: ServoJoint(20.0, 70.0, 70.0, 90.0, 60.0))
    grip_open_deg: float = 20.0
    grip_closed_deg: float = 70.0
    base_center_deg: float = 90.0   # servo angle at which the arm points along +X
    base_sign: int = 1              # +1: increasing servo angle turns the arm towards +Y
    shoulder: DCJoint = field(default_factory=lambda: DCJoint(
        True, 20.0, 150.0, 200, 0.0, 600, 90.0, 60, 960, 110, 255, 6.0, 0.0, 1.5, 150, 255, 4))
    elbow: DCJoint = field(default_factory=lambda: DCJoint(
        True, -60.0, 60.0, 300, -45.0, 700, 45.0, 60, 960, 80, 255, 2.0, 0.0, 0.9, 80, 255, 4))
    mapping: Mapping = field(default_factory=Mapping)
    gamepad: Gamepad = field(default_factory=Gamepad)
    serial: SerialCfg = field(default_factory=SerialCfg)
    plantilla: Plantilla = field(default_factory=Plantilla)
    checks: Checks = field(default_factory=Checks)
    ik_enabled: bool = True          # False -> the GUI never imports inverse_kinematics.py

    def to_dict(self) -> dict:
        return asdict(self)


def _merge(obj, data: dict):
    for f in fields(obj):
        if f.name not in data:
            continue
        cur = getattr(obj, f.name)
        val = data[f.name]
        if is_dataclass(cur) and isinstance(val, dict):
            _merge(cur, val)
        else:
            setattr(obj, f.name, val)


DEFAULT_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "arm_config.json")


def load(path: Optional[str] = None) -> Config:
    cfg = Config()
    path = path or DEFAULT_PATH
    if os.path.exists(path):
        with open(path, encoding="utf-8") as fh:
            _merge(cfg, json.load(fh))
    return cfg


def apply_firmware_limits(cfg: Config, c: dict) -> None:
    """Use the limits reported by the board ('C' line) so PC and firmware agree."""
    cfg.base.min_deg, cfg.base.max_deg = c["base_min"], c["base_max"]
    cfg.shoulder.min_deg, cfg.shoulder.max_deg = c["sh_min"], c["sh_max"]
    cfg.elbow.min_deg, cfg.elbow.max_deg = c["el_min"], c["el_max"]
    cfg.gripper.min_deg, cfg.gripper.max_deg = c["grip_min"], c["grip_max"]
    cfg.shoulder.has_feedback = c["sh_fb"]
    cfg.elbow.has_feedback = c["el_fb"]
    cfg.geometry.parallelogram = c["parallelogram"]
    cfg.geometry.interlink_min_deg, cfg.geometry.interlink_max_deg = c["il_min"], c["il_max"]
    cfg.grip_open_deg, cfg.grip_closed_deg = c["grip_open"], c["grip_closed"]
