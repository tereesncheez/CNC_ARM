"""Small Pygame widget set (no external GUI library needed)."""
from __future__ import annotations

import math
from typing import Callable, List, Optional

import pygame

# ---------------------------------------------------------------- theme
BG = (24, 27, 33)
PANEL = (34, 38, 46)
PANEL_EDGE = (55, 61, 73)
TEXT = (225, 229, 236)
MUTED = (140, 148, 162)
ACCENT = (90, 160, 255)
OK = (80, 200, 120)
WARN = (240, 180, 60)
BAD = (235, 80, 80)
MEASURED = (90, 200, 255)       # sensor data
COMMANDED = (250, 200, 80)      # commanded / target
PREVIEW = (120, 240, 160)       # IK preview
UNKNOWN = (110, 115, 125)

_fonts = {}


def font(size: int = 15, bold: bool = False) -> pygame.font.Font:
    key = (size, bold)
    if key not in _fonts:
        f = pygame.font.SysFont("dejavusans,arial,helvetica", size, bold=bold)
        _fonts[key] = f
    return _fonts[key]


def text(surf, s, pos, color=TEXT, size=15, bold=False, anchor="topleft"):
    img = font(size, bold).render(str(s), True, color)
    r = img.get_rect(**{anchor: pos})
    surf.blit(img, r)
    return r


def panel(surf, rect, title: Optional[str] = None):
    pygame.draw.rect(surf, PANEL, rect, border_radius=8)
    pygame.draw.rect(surf, PANEL_EDGE, rect, 1, border_radius=8)
    if title:
        text(surf, title, (rect.x + 10, rect.y + 6), MUTED, 13, True)


class Widget:
    def __init__(self, rect):
        self.rect = pygame.Rect(rect)
        self.enabled = True
        self.visible = True

    def handle(self, ev) -> bool:
        return False

    def draw(self, surf):
        pass


class Button(Widget):
    def __init__(self, rect, label, on_click: Callable[[], None], color=ACCENT, toggle=False, tooltip=""):
        super().__init__(rect)
        self.label, self.on_click, self.color, self.toggle = label, on_click, color, toggle
        self.active = False
        self._hover = False
        self.tooltip = tooltip

    def handle(self, ev):
        if not (self.visible and self.enabled):
            return False
        if ev.type == pygame.MOUSEMOTION:
            self._hover = self.rect.collidepoint(ev.pos)
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and self.rect.collidepoint(ev.pos):
            self.on_click()
            return True
        return False

    def draw(self, surf):
        if not self.visible:
            return
        if not self.enabled:
            bg, fg = (50, 54, 62), (100, 105, 115)
        elif self.toggle and self.active:
            bg, fg = self.color, (15, 15, 20)
        else:
            c = self.color
            bg = tuple(min(255, int(v * (0.45 if self._hover else 0.32))) for v in c)
            fg = TEXT
        pygame.draw.rect(surf, bg, self.rect, border_radius=6)
        pygame.draw.rect(surf, self.color if self.enabled else PANEL_EDGE, self.rect, 1, border_radius=6)
        text(surf, self.label, self.rect.center, fg, 14, True, anchor="center")


class TextInput(Widget):
    def __init__(self, rect, value="", label="", numeric=True):
        super().__init__(rect)
        self.value, self.label, self.numeric = str(value), label, numeric
        self.focused = False

    def handle(self, ev):
        if not (self.visible and self.enabled):
            return False
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
            self.focused = self.rect.collidepoint(ev.pos)
            return self.focused
        if ev.type == pygame.KEYDOWN and self.focused:
            if ev.key == pygame.K_BACKSPACE:
                self.value = self.value[:-1]
            elif ev.key in (pygame.K_RETURN, pygame.K_TAB, pygame.K_ESCAPE):
                self.focused = False
            elif ev.unicode and (not self.numeric or ev.unicode in "0123456789.-+"):
                if len(self.value) < 10:
                    self.value += ev.unicode
            return True
        return False

    def number(self) -> Optional[float]:
        try:
            return float(self.value)
        except ValueError:
            return None

    def draw(self, surf):
        if self.label:
            text(surf, self.label, (self.rect.x - 6, self.rect.centery), MUTED, 14, anchor="midright")
        bad = self.numeric and self.number() is None
        pygame.draw.rect(surf, (20, 22, 27), self.rect, border_radius=5)
        edge = ACCENT if self.focused else (BAD if bad else PANEL_EDGE)
        pygame.draw.rect(surf, edge, self.rect, 1, border_radius=5)
        text(surf, self.value + ("|" if self.focused and (pygame.time.get_ticks() // 500) % 2 else ""),
             (self.rect.x + 6, self.rect.centery), TEXT, 15, anchor="midleft")


class VirtualStick(Widget):
    """Draggable on-screen joystick; springs back to the centre on release.
    Also shows the live values of whatever source is active."""

    def __init__(self, rect, label, on_change: Callable[[float, float], None]):
        super().__init__(rect)
        self.label, self.on_change = label, on_change
        self.dragging = False
        self.x = self.y = 0.0           # mouse value
        self.show_x = self.show_y = 0.0  # what is displayed (active source)
        self.deadzone = 0.1

    @property
    def radius(self):
        return min(self.rect.w, self.rect.h) // 2 - 8

    def _set_from(self, pos):
        cx, cy = self.rect.center
        dx, dy = (pos[0] - cx) / self.radius, -(pos[1] - cy) / self.radius
        m = math.hypot(dx, dy)
        if m > 1:
            dx, dy = dx / m, dy / m
        self.x, self.y = dx, dy
        self.on_change(self.x, self.y)

    def handle(self, ev):
        if not (self.visible and self.enabled):
            return False
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and self.rect.collidepoint(ev.pos):
            self.dragging = True
            self._set_from(ev.pos)
            return True
        if ev.type == pygame.MOUSEMOTION and self.dragging:
            self._set_from(ev.pos)
            return True
        if ev.type == pygame.MOUSEBUTTONUP and ev.button == 1 and self.dragging:
            self.dragging = False
            self.x = self.y = 0.0
            self.on_change(0.0, 0.0)
            return True
        return False

    def draw(self, surf):
        cx, cy = self.rect.center
        r = self.radius
        pygame.draw.circle(surf, (20, 22, 27), (cx, cy), r)
        pygame.draw.circle(surf, PANEL_EDGE if self.enabled else (45, 48, 55), (cx, cy), r, 2)
        pygame.draw.circle(surf, (60, 50, 40), (cx, cy), max(2, int(r * self.deadzone)), 1)
        pygame.draw.line(surf, (45, 50, 60), (cx - r, cy), (cx + r, cy))
        pygame.draw.line(surf, (45, 50, 60), (cx, cy - r), (cx, cy + r))
        kx, ky = cx + self.show_x * r, cy - self.show_y * r
        col = ACCENT if self.enabled else UNKNOWN
        pygame.draw.line(surf, col, (cx, cy), (kx, ky), 2)
        pygame.draw.circle(surf, col, (int(kx), int(ky)), 12)
        text(surf, f"{self.label}  X {self.show_x:+.2f}  Y {self.show_y:+.2f}",
             (self.rect.centerx, self.rect.bottom + 4), TEXT, 12, anchor="midtop")


class SpringSlider(Widget):
    """Horizontal slider in [-1, 1] that returns to 0 when released."""

    def __init__(self, rect, label, on_change: Callable[[float], None]):
        super().__init__(rect)
        self.label, self.on_change = label, on_change
        self.value = 0.0
        self.show = 0.0
        self.dragging = False

    def _set(self, x):
        v = (x - self.rect.centerx) / (self.rect.w / 2)
        self.value = max(-1.0, min(1.0, v))
        self.on_change(self.value)

    def handle(self, ev):
        if not (self.visible and self.enabled):
            return False
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and self.rect.collidepoint(ev.pos):
            self.dragging = True
            self._set(ev.pos[0])
            return True
        if ev.type == pygame.MOUSEMOTION and self.dragging:
            self._set(ev.pos[0])
            return True
        if ev.type == pygame.MOUSEBUTTONUP and self.dragging:
            self.dragging = False
            self.value = 0.0
            self.on_change(0.0)
            return True
        return False

    def draw(self, surf):
        r = self.rect
        pygame.draw.rect(surf, (20, 22, 27), r, border_radius=4)
        pygame.draw.rect(surf, PANEL_EDGE, r, 1, border_radius=4)
        pygame.draw.line(surf, MUTED, (r.centerx, r.y + 2), (r.centerx, r.bottom - 2))
        w = int(self.show * r.w / 2)
        bar = pygame.Rect(min(r.centerx, r.centerx + w), r.y + 3, abs(w), r.h - 6)
        pygame.draw.rect(surf, ACCENT if self.enabled else UNKNOWN, bar, border_radius=3)
        text(surf, self.label, (r.x - 8, r.centery), TEXT, 14, anchor="midright")


def bar_signed(surf, rect, value, vmax, color, label=""):
    """Signed bar (e.g. PWM -255..255): direction + magnitude."""
    pygame.draw.rect(surf, (20, 22, 27), rect, border_radius=4)
    pygame.draw.line(surf, MUTED, (rect.centerx, rect.y), (rect.centerx, rect.bottom))
    w = int(max(-1, min(1, value / vmax)) * rect.w / 2)
    pygame.draw.rect(surf, color, pygame.Rect(min(rect.centerx, rect.centerx + w), rect.y + 2, abs(w), rect.h - 4),
                     border_radius=3)
    if label:
        text(surf, label, (rect.right + 8, rect.centery), TEXT, 13, anchor="midleft")


def bar_range(surf, rect, value, vmin, vmax, color, label="", marker=None, marker_color=COMMANDED):
    pygame.draw.rect(surf, (20, 22, 27), rect, border_radius=4)
    if value is not None:
        f = (value - vmin) / (vmax - vmin) if vmax != vmin else 0
        f = max(0.0, min(1.0, f))
        pygame.draw.rect(surf, color, pygame.Rect(rect.x, rect.y + 2, int(f * rect.w), rect.h - 4), border_radius=3)
    if marker is not None:
        f = max(0.0, min(1.0, (marker - vmin) / (vmax - vmin)))
        x = rect.x + int(f * rect.w)
        pygame.draw.line(surf, marker_color, (x, rect.y - 2), (x, rect.bottom + 2), 3)
    if label:
        text(surf, label, (rect.right + 8, rect.centery), TEXT, 13, anchor="midleft")
