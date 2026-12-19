"""Arduino connection over serial. Joint data sources:
  "sensor"    -> potentiometer readings sent by the Arduino
Servo angles are always *commanded* values: hobby servos give no feedback.
"""
from __future__ import annotations

import collections
import math
import time
from dataclasses import dataclass, field
from typing import List, Optional

from . import protocol as P
from .config import Config, apply_firmware_limits
from .serial_link import SerialLink, list_ports, wait_for_banner


@dataclass
class RobotState:
    connected: bool = False
    source: str = "none"                  # "sensor" | "none"
    mode: int = P.MODE_MANUAL_LOCAL
    estop: bool = False
    faults: List[str] = field(default_factory=list)
    local_joy_ok: bool = False
    sh_feedback: bool = False
    el_feedback: bool = False
    axes: List[float] = field(default_factory=lambda: [0.0] * 4)   # axes as the board uses them
    base_cmd: float = 90.0                # servo commands (deg)
    grip_cmd: float = 70.0
    sh_deg: Optional[float] = None        # None = no feedback available
    el_deg: Optional[float] = None
    sh_raw: Optional[int] = None
    el_raw: Optional[int] = None
    sh_tgt: Optional[float] = None        # AUTO targets
    el_tgt: Optional[float] = None
    sh_pwm: int = 0
    el_pwm: int = 0
    reached: bool = False
    fine: bool = False
    data_age: float = math.inf            # seconds since last status line
    status: str = "disconnected"


class RobotBackend:

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.state = RobotState(base_cmd=cfg.base.start_deg, grip_cmd=cfg.gripper.start_deg)
        self.log = collections.deque(maxlen=200)
        self.raw_lines = collections.deque(maxlen=12)

    def _log(self, text: str):
        self.log.append(f"{time.strftime('%H:%M:%S')}  {text}")

    # interface -----------------------------------------------------------
    def connect(self, port: Optional[str] = None) -> bool: ...
    def disconnect(self) -> None: ...
    def update(self) -> None: ...
    def request_mode(self, mode: int) -> None: self._send(P.cmd_mode(mode))
    def set_pc_axes(self, axes, buttons: int = 0) -> None: self._pending_axes = (list(axes), buttons)
    def send_target(self, base, sh, el, grip) -> None: self._send(P.cmd_target(base, sh, el, grip))
    def estop(self) -> None: self._send(P.cmd_estop()); self._log("E-STOP sent")
    def reset(self) -> None: self._send(P.cmd_reset())
    def set_gains(self, joint, kp, ki, kd) -> None: self._send(P.cmd_gains(joint, kp, ki, kd))
    def _send(self, text: str) -> None: ...


# =====================================================================
class HardwareRobot(RobotBackend):
    def __init__(self, cfg: Config):
        super().__init__(cfg)
        self.link = SerialLink()
        self._pending_axes = None
        self._last_tx = 0.0
        self._last_axes_tx = 0.0
        self._last_rx = 0.0
        self.fw_config: Optional[dict] = None

    @staticmethod
    def ports() -> List[str]:
        return list_ports()

    def connect(self, port: Optional[str] = None) -> bool:
        try:
            self.link.open(port, self.cfg.serial.baud)
        except Exception as exc:
            self.state.status = f"cannot open {port}: {exc}"
            self._log(self.state.status)
            return False
        self._log(f"opened {port}, waiting for the Arduino to boot...")
        if not wait_for_banner(self.link, 3.0):
            self._log("no data yet from the board (wrong port or baud rate?)")
        self.link.write(P.cmd_query_config())
        self.state.connected = True
        self.state.source = "sensor"
        self.state.status = f"connected to {port}"
        self._last_rx = time.time()
        return True

    def disconnect(self) -> None:
        if self.link.is_open:
            self.link.write(P.cmd_mode(P.MODE_MANUAL_LOCAL))     # hand control back to the sticks
        self.link.close()
        self.state = RobotState(status="disconnected")
        self._log("disconnected")

    def _send(self, text: str) -> None:
        if self.link.write(text):
            self._last_tx = time.time()

    def update(self) -> None:
        if not self.state.connected:
            return
        now = time.time()
        if self.link.error:
            self.state.status = f"serial error: {self.link.error}"
            self._log(self.state.status + "  (the board stops the motors by itself after 300 ms)")
            self.link.close()
            self.state.connected = False
            self.state.source = "none"
            return
        for line in self.link.drain():
            self.raw_lines.append(line)
            msg = P.parse_line(line)
            if msg is None:
                continue
            kind, data = msg
            if kind == "S":
                self._last_rx = now
                self._apply(data)
            elif kind == "C":
                self.fw_config = data
                apply_firmware_limits(self.cfg, data)
                self._log("limits loaded from the board")
            elif kind == "I":
                self._log(data)
            elif kind == "!":
                self._log("BOARD: " + data)
        self.state.data_age = now - self._last_rx
        if self.state.data_age > self.cfg.serial.stale_telemetry_s:
            self.state.status = f"no status from the board for {self.state.data_age:.1f} s"
        else:
            self.state.status = f"connected to {self.link.port}"

        # outgoing: joystick axes (PC manual) or heartbeat
        if self._pending_axes is not None and self.state.mode == P.MODE_MANUAL_PC \
                and now - self._last_axes_tx >= self.cfg.serial.axes_period_s:
            axes, buttons = self._pending_axes
            self._send(P.cmd_axes(axes, buttons))
            self._last_axes_tx = now
        if now - self._last_tx >= self.cfg.serial.heartbeat_s:
            self._send(P.cmd_heartbeat())

    def _apply(self, t: P.Telemetry):
        s = self.state
        s.mode, s.estop, s.faults = t.mode, t.estop, t.fault_list()
        s.local_joy_ok = bool(t.flags & P.FL_LOCAL_JOY_OK)
        s.sh_feedback = bool(t.flags & P.FL_SH_FEEDBACK)
        s.el_feedback = bool(t.flags & P.FL_EL_FEEDBACK)
        s.reached = bool(t.flags & P.FL_AUTO_REACHED)
        s.fine = bool(t.flags & P.FL_FINE)
        s.axes = t.axes
        s.base_cmd, s.grip_cmd = t.base_deg, t.grip_deg
        s.sh_raw, s.sh_deg, s.sh_tgt, s.sh_pwm = t.sh_raw, t.sh_deg, t.sh_tgt, t.sh_pwm
        s.el_raw, s.el_deg, s.el_tgt, s.el_pwm = t.el_raw, t.el_deg, t.el_tgt, t.el_pwm
