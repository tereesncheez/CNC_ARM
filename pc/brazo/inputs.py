"""Interchangeable joystick input sources for the PC side.

Each source returns `InputFrame(axes=[lx, ly, rx, ry], buttons=bitmask, estop=bool)`
with axes in [-1, 1] BEFORE the dead zone (the firmware applies it, so the
behaviour is identical to the physical sticks).

  * ArduinoJoysticks - the two analog sticks wired to the Arduino. The board
                       reads them itself (MANUAL_LOCAL); the PC only displays
                       what the board reports.
  * GamepadInput     - USB / Bluetooth pad through pygame.joystick.
  * VirtualInput     - on-screen sticks / sliders and the keyboard.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import List, Optional

import pygame

from . import protocol as P
from .config import Config


@dataclass
class InputFrame:
    axes: List[float] = field(default_factory=lambda: [0.0] * 4)
    buttons: int = 0
    estop: bool = False


class InputSource:
    name = "?"
    drives_pc_mode = True      # False: the board reads its own sticks

    def available(self) -> bool:
        return True

    def describe(self) -> str:
        return self.name

    def read(self) -> InputFrame:
        return InputFrame()


class ArduinoJoysticks(InputSource):
    name = "Arduino joysticks"
    drives_pc_mode = False

    def describe(self) -> str:
        return "physical sticks on the Arduino (works without the PC)"


class GamepadInput(InputSource):
    name = "USB/Bluetooth gamepad"

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.pad: Optional[pygame.joystick.JoystickType] = None
        self.raw_axes: List[float] = []
        self._estop_prev = False

    def refresh(self):
        if not pygame.joystick.get_init():
            pygame.joystick.init()
        if self.pad is None and pygame.joystick.get_count() > 0:
            self.pad = pygame.joystick.Joystick(0)
            self.pad.init()

    def handle_event(self, ev):
        if ev.type == pygame.JOYDEVICEADDED and self.pad is None:
            self.refresh()
        elif ev.type == pygame.JOYDEVICEREMOVED:
            self.pad = None

    def available(self) -> bool:
        self.refresh()
        return self.pad is not None

    def describe(self) -> str:
        return self.pad.get_name() if self.pad else "no gamepad found (plug one in)"

    def read(self) -> InputFrame:
        f = InputFrame()
        if not self.available():
            return f
        g = self.cfg.gamepad
        n = self.pad.get_numaxes()
        self.raw_axes = [self.pad.get_axis(i) for i in range(n)]

        def ax(i, inv=False):
            v = self.raw_axes[i] if 0 <= i < n else 0.0
            return -v if inv else v

        f.axes = [ax(g.axis_lx), ax(g.axis_ly, g.invert_y), ax(g.axis_rx), ax(g.axis_ry, g.invert_y)]
        nb = self.pad.get_numbuttons()
        btn = lambda i: 0 <= i < nb and self.pad.get_button(i)
        if btn(g.button_grip_toggle):
            f.buttons |= P.BTN_GRIP_TOGGLE
        if btn(g.button_fine):
            f.buttons |= P.BTN_FINE
        e = bool(btn(g.button_estop))
        f.estop = e and not self._estop_prev
        self._estop_prev = e
        return f


class VirtualInput(InputSource):
    """On-screen sticks + keyboard (WASD = left stick, arrow keys = right stick)."""
    name = "Virtual sticks / keyboard"

    def __init__(self):
        self.mouse_axes = [0.0] * 4       # written by the GUI widgets
        self.buttons = 0
        self.keyboard_enabled = True
        self._toggle_until = 0.0

    def press_grip_toggle(self):
        # held for 150 ms so the board sees the press even at 30 Hz axis updates
        self._toggle_until = time.time() + 0.15

    def read(self) -> InputFrame:
        axes = list(self.mouse_axes)
        if self.keyboard_enabled:
            k = pygame.key.get_pressed()
            kb = [(k[pygame.K_d] - k[pygame.K_a]), (k[pygame.K_w] - k[pygame.K_s]),
                  (k[pygame.K_RIGHT] - k[pygame.K_LEFT]), (k[pygame.K_UP] - k[pygame.K_DOWN])]
            for i in range(4):
                if kb[i]:
                    axes[i] = float(kb[i])
            if k[pygame.K_LSHIFT] or k[pygame.K_RSHIFT]:
                self.buttons |= P.BTN_FINE
            else:
                self.buttons &= ~P.BTN_FINE
        b = self.buttons | (P.BTN_GRIP_TOGGLE if time.time() < self._toggle_until else 0)
        return InputFrame(axes=axes, buttons=b)
