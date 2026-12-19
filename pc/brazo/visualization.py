"""Arm drawing: side view (plane of the arm) and top view.

Layers, each with its own colour and legend entry:
  * measured   - pose from the potentiometers (real hardware only)
  * target     - AUTO joint targets being tracked by the board
  * IK preview - the configuration computed by inverse_kinematics.py
  * paths      - planned path of the gripper tip before / during a move (23 Nov)
Joints without feedback are drawn grey and dashed ("unknown").
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

import pygame

from . import kinematics as K
from . import plantilla as T
from .config import Config
from . import widgets as W


def _dashed(surf, color, a, b, width=2, dash=8):
    ax, ay = a
    bx, by = b
    L = math.hypot(bx - ax, by - ay)
    if L < 1:
        return
    n = int(L / dash)
    for i in range(0, n, 2):
        t0, t1 = i / n, min(1, (i + 1) / n)
        pygame.draw.line(surf, color, (ax + (bx - ax) * t0, ay + (by - ay) * t0),
                         (ax + (bx - ax) * t1, ay + (by - ay) * t1), width)


class ArmView:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self._workspace: Optional[List[Tuple[float, float]]] = None
        self._ws_key = None

    # --------------------------------------------------------------- helpers
    def _scale(self, rect) -> Tuple[float, Tuple[int, int]]:
        g = self.cfg.geometry
        reach = g.shoulder_offset + g.upper_arm + g.forearm + abs(g.tool_x) + 20
        s = min(rect.w / (reach * 1.25), rect.h / (reach + g.base_height + 40) * 0.9)
        origin = (rect.x + int(rect.w * 0.22), rect.bottom - 30)
        return s, origin

    def workspace(self) -> List[Tuple[float, float]]:
        """Reachable tool points (r, z) inside the joint limits (sampled)."""
        c = self.cfg
        key = (c.geometry.upper_arm, c.geometry.forearm, c.geometry.tool_x, c.geometry.tool_z,
               c.geometry.base_height, c.geometry.shoulder_offset, c.geometry.parallelogram,
               c.shoulder.min_deg, c.shoulder.max_deg, c.elbow.min_deg, c.elbow.max_deg,
               c.geometry.interlink_min_deg, c.geometry.interlink_max_deg)
        if key != self._ws_key:
            pts = []
            n = 36
            for i in range(n + 1):
                s = c.shoulder.min_deg + (c.shoulder.max_deg - c.shoulder.min_deg) * i / n
                for j in range(n + 1):
                    e = c.elbow.min_deg + (c.elbow.max_deg - c.elbow.min_deg) * j / n
                    if c.geometry.parallelogram:
                        il = K.interlink_deg(c, s, e)
                        if not c.geometry.interlink_min_deg <= il <= c.geometry.interlink_max_deg:
                            continue
                    pts.append(K.planar_points(c, s, e)["tool"])
            self._workspace, self._ws_key = pts, key
        return self._workspace

    # --------------------------------------------------------------- side view
    @staticmethod
    def _polyline(surf, color, pts, width):
        if len(pts) < 2:
            return
        pygame.draw.lines(surf, color, False, pts, width)
        pygame.draw.circle(surf, color, [int(v) for v in pts[0]], width + 2, 1)      # start
        ex, ey = pts[-1]
        px, py = pts[max(0, len(pts) - 4)]
        L = math.hypot(ex - px, ey - py)
        if L > 0.5:                                                                  # arrow at the end
            ux, uy = (ex - px) / L, (ey - py) / L
            for sg in (-1, 1):
                pygame.draw.line(surf, color, (ex, ey), (ex - 10 * ux + sg * 5 * uy, ey - 10 * uy - sg * 5 * ux), width)
        pygame.draw.circle(surf, color, (int(ex), int(ey)), width + 2)

    def draw_side(self, surf, rect, layers: list, grip_open: float, grip_color, title_note="", paths=None):
        """layers: list of dicts {sh, el, color, dashed, label, width}; first = main pose."""
        W.panel(surf, rect, "SIDE VIEW (arm plane)  " + title_note)
        clip = surf.get_clip()
        surf.set_clip(rect.inflate(-4, -4))
        s, (ox, oy) = self._scale(rect)
        to_px = lambda p: (ox + p[0] * s, oy - p[1] * s)

        # grid + table
        for mm in range(-100, 450, 50):
            x = ox + mm * s
            pygame.draw.line(surf, (40, 44, 52), (x, rect.y + 24), (x, oy), 1)
        for mm in range(0, 450, 50):
            y = oy - mm * s
            if y < rect.y + 30:
                break
            pygame.draw.line(surf, (40, 44, 52), (rect.x + 4, y), (rect.right - 4, y), 1)
            W.text(surf, f"{mm}", (rect.x + 6, y - 14), (85, 90, 100), 11)
        pygame.draw.line(surf, W.MUTED, (rect.x + 4, oy), (rect.right - 4, oy), 2)
        for p in self.workspace():
            surf.set_at((int(ox + p[0] * s), int(oy - p[1] * s)), (55, 75, 65))

        g = self.cfg.geometry
        # base column
        col = pygame.Rect(0, 0, 34, g.base_height * s)
        col.midbottom = (ox + g.shoulder_offset * s * 0.5, oy)
        pygame.draw.rect(surf, (70, 75, 85), col, border_radius=4)

        for i, L in enumerate(reversed(layers)):
            if L is None or L.get("sh") is None or L.get("el") is None:
                continue
            pts = K.planar_points(self.cfg, L["sh"], L["el"])
            sh, el, wr, tl = (to_px(pts[k]) for k in ("shoulder", "elbow", "wrist", "tool"))
            w = L.get("width", 6)
            color = L["color"]
            line = _dashed if L.get("dashed") else (lambda srf, c, a, b, width=2: pygame.draw.line(srf, c, a, b, width))
            line(surf, color, sh, el, w)
            line(surf, color, el, wr, w)
            line(surf, color, wr, (wr[0] + g.tool_x * s * 0.6, wr[1]) if g.parallelogram else tl, max(2, w - 2))
            for p in (sh, el, wr):
                pygame.draw.circle(surf, color, (int(p[0]), int(p[1])), max(3, w // 2 + 2))
            if L is layers[0]:
                self._gripper(surf, wr, tl, s, grip_open, grip_color)
            else:
                pygame.draw.circle(surf, color, (int(tl[0]), int(tl[1])), 5, 2)
        # planned path of the tip: [(r, z) mm], colour, width
        for pts, color, width in (paths or []):
            self._polyline(surf, color, [to_px(p) for p in pts], width)
        surf.set_clip(clip)

    def _gripper(self, surf, wrist, tool, s, opening, color):
        # two jaws around the tool point, gap proportional to the opening
        gap = (4 + 22 * opening) * s
        tx, ty = tool
        pygame.draw.line(surf, color, wrist, (tx - 6, ty), 4)
        for sgn in (-1, 1):
            pygame.draw.line(surf, color, (tx - 8, ty + sgn * gap / 2), (tx + 14 * s / 0.8, ty + sgn * gap / 2), 4)
        pygame.draw.line(surf, color, (tx - 8, ty - gap / 2), (tx - 8, ty + gap / 2), 3)

    # --------------------------------------------------------------- top view
    def _plantilla(self, surf, cx, cy, s):
        """Professor's grid template seen from above (base axis at the ray centre)."""
        c = self.cfg
        to_px = lambda xc, yc: (lambda X, Y: (cx - Y * s, cy - X * s))(*T.a_robot(c, xc, yc))
        xl, xr, yf = T.hoja_cm(c)
        step = c.plantilla.cuadro_mm / 10.0
        sheet = [to_px(xl, 0), to_px(xr, 0), to_px(xr, yf), to_px(xl, yf)]
        pygame.draw.polygon(surf, (34, 38, 46), sheet)
        k = math.ceil(xl / step)
        while k * step <= xr:
            pygame.draw.line(surf, (52, 57, 66), to_px(k * step, 0), to_px(k * step, yf), 1)
            k += 1
        k = 1
        while k * step <= yf:
            pygame.draw.line(surf, (52, 57, 66), to_px(xl, k * step), to_px(xr, k * step), 1)
            k += 1
        R = 2 * math.hypot(yf, max(-xl, xr))
        for deg in range(0, 181, 5):
            col = (70, 100, 150) if deg % 30 == 0 else (45, 62, 92)
            pygame.draw.line(surf, col, to_px(0, 0), to_px(*T.polar_a_xy(deg, R)), 1)
        p = to_px(xr * 0.75, yf * 0.04 + 1.2)
        W.text(surf, "x+", (p[0] - 8, p[1]), (90, 120, 170), 11)

    def draw_top(self, surf, rect, layers: list, target_xy=None, show_plantilla=False, paths=None):
        """layers: list of dicts {base, sh, el, color, dashed}"""
        W.panel(surf, rect, "TOP VIEW")
        c = self.cfg
        g = c.geometry
        cx, cy = rect.centerx, rect.bottom - 26
        reach = g.shoulder_offset + g.upper_arm + g.forearm + abs(g.tool_x)
        s = min(rect.w / 2.3, rect.h - 40) / reach
        clip = surf.get_clip()
        surf.set_clip(rect.inflate(-4, -4))
        if show_plantilla:
            self._plantilla(surf, cx, cy, s)
        # allowed base sector
        for deg in range(int(c.base.min_deg), int(c.base.max_deg) + 1, 2):
            a = K.base_angle_rad(c, deg)
            p = (cx - math.sin(a) * reach * s, cy - math.cos(a) * reach * s)
            surf.set_at((int(p[0]), int(p[1])), (70, 80, 95))
        pygame.draw.circle(surf, (70, 75, 85), (cx, cy), 12)
        # +X is drawn pointing up (forward), +Y to the left
        to_px = lambda x, y: (cx - y * s, cy - x * s)
        W.text(surf, "+X", (cx + 4, rect.y + 22), W.MUTED, 12)
        W.text(surf, "+Y", (rect.x + 8, cy - 16), W.MUTED, 12)
        for L in reversed(layers):
            if L is None or L.get("base") is None:
                continue
            sh, el = L.get("sh"), L.get("el")
            if sh is None or el is None:
                r = reach * 0.6
                a = K.base_angle_rad(c, L["base"])
                tip = (r * math.cos(a), r * math.sin(a))
            else:
                tip = K.tool_position(c, L["base"], sh, el)[:2]
            line = _dashed if L.get("dashed") else (lambda srf, col, a, b, width=2: pygame.draw.line(srf, col, a, b, width))
            line(surf, L["color"], (cx, cy), to_px(*tip), L.get("width", 5))
            pygame.draw.circle(surf, L["color"], [int(v) for v in to_px(*tip)], 5)
        for pts, color, width in (paths or []):
            self._polyline(surf, color, [to_px(*p) for p in pts], width)
        if target_xy is not None:
            p = to_px(*target_xy)
            pygame.draw.line(surf, W.PREVIEW, (p[0] - 7, p[1] - 7), (p[0] + 7, p[1] + 7), 2)
            pygame.draw.line(surf, W.PREVIEW, (p[0] - 7, p[1] + 7), (p[0] + 7, p[1] - 7), 2)
        surf.set_clip(clip)

    def mark_target_side(self, surf, rect, r, z):
        s, (ox, oy) = self._scale(rect)
        p = (ox + r * s, oy - z * s)
        pygame.draw.circle(surf, W.PREVIEW, (int(p[0]), int(p[1])), 8, 2)
        pygame.draw.line(surf, W.PREVIEW, (p[0] - 12, p[1]), (p[0] + 12, p[1]), 1)
        pygame.draw.line(surf, W.PREVIEW, (p[0], p[1] - 12), (p[0], p[1] + 12), 1)
