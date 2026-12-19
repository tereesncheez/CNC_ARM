"""Ways (routes) to reach a pose, so you can choose one before moving (23 Nov 2026).

A route is a list of WAYPOINTS (base, shoulder, elbow). The GUI sends them one
by one to the board (T command) and goes to the next one when the arm is close.

Options offered for one goal:
  * Direct              - every joint straight to the goal (each at its own speed)
  * Up, turn, down      - first lift the arm, then turn the base, then go down
  * Base first          - first turn the base, then move shoulder + elbow
  * Other elbow         - the other IK solution (elbow up / elbow down), if valid
  * Same way back       - repeat BACKWARDS the movement you made since the arm
                          was at that pose (needs the history, see Historial)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from . import seguridad as SAFE
from .config import Config

Pose = Tuple[float, float, float]

COLORS = [(255, 150, 60), (90, 210, 255), (255, 110, 200), (200, 230, 90), (240, 240, 240)]


@dataclass
class Route:
    name: str
    waypoints: List[Pose]
    color: Tuple[int, int, int] = (255, 150, 60)
    problems: List[str] = field(default_factory=list)
    poses: List[Pose] = field(default_factory=list)      # dense path, for drawing


def _close(a: Pose, b: Pose, tol: float) -> bool:
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def _clamp(cfg: Config, p: Pose) -> Pose:
    b, s, e = p
    return (max(cfg.base.min_deg, min(cfg.base.max_deg, b)),
            max(cfg.shoulder.min_deg, min(cfg.shoulder.max_deg, s)),
            max(cfg.elbow.min_deg, min(cfg.elbow.max_deg, e)))


def dense(cfg: Config, start: Pose, waypoints: Sequence[Pose]) -> List[Pose]:
    out, cur = [], tuple(start)
    for w in waypoints:
        seg = SAFE.plan_path(cfg, cur, tuple(w))
        out += seg if not out else seg[1:]
        cur = tuple(w)
    return out


def decimate(poses: Sequence[Pose], step_deg: float) -> List[Pose]:
    """Keep a pose only when some joint moved at least step_deg from the last kept one."""
    if not poses:
        return []
    out = [tuple(poses[0])]
    for p in poses[1:]:
        if not _close(p, out[-1], step_deg - 1e-9):
            out.append(tuple(p))
    if tuple(poses[-1]) != out[-1]:
        out.append(tuple(poses[-1]))
    return out


# ------------------------------------------------------------------ history
class Historial:
    """Poses the arm has really been in (from the pots), oldest first.
    A new pose is stored when a joint moved more than STEP degrees."""
    STEP = 2.0
    MAX = 3000

    def __init__(self):
        self.poses: List[Pose] = []

    def add(self, pose: Pose) -> None:
        p = tuple(round(v, 1) for v in pose)
        if not self.poses or not _close(p, self.poses[-1], self.STEP):
            self.poses.append(p)
            if len(self.poses) > self.MAX:
                del self.poses[: len(self.poses) - self.MAX]

    def clear(self) -> None:
        self.poses = []

    def way_back(self, goal: Pose, tol: float = 3.0, now: Optional[Pose] = None) -> Optional[List[Pose]]:
        """Waypoints that undo the movement made since the arm was last at `goal`
        (newest -> oldest), or None if the arm has not been there."""
        idx = None
        for i in range(len(self.poses) - 1, -1, -1):
            if _close(self.poses[i], goal, tol):
                idx = i
                break
        if idx is None or idx >= len(self.poses) - 1:
            return None
        back = list(reversed(self.poses[idx:]))           # from now back to the goal
        if now is not None and _close(back[0], now, 0.5):
            back = back[1:]
        back = decimate(back, 5.0)
        back[-1] = tuple(goal)                             # finish exactly on the goal
        return back if len(back) >= 2 else None


# ------------------------------------------------------------------ options
def options(cfg: Config, start: Pose, goal: Pose, other_goal: Optional[Pose] = None,
            history: Optional[Historial] = None) -> List[Route]:
    start, goal = tuple(start), tuple(goal)
    out: List[Route] = []
    if history is not None:
        back = history.way_back(goal, now=start)
        if back:
            out.append(Route("Same way back (undo last move)", back))
    out.append(Route("Direct", [goal]))
    hi_s = max(start[1], goal[1], 80.0)
    hi_e = max(start[2], goal[2], 0.0)
    up1 = _clamp(cfg, (start[0], hi_s, hi_e))
    up2 = _clamp(cfg, (goal[0], hi_s, hi_e))
    if not (_close(up1, start, 3) and _close(up2, goal, 3)):
        out.append(Route("Up, turn the base, down", [w for w in (up1, up2, goal)]))
    if abs(goal[0] - start[0]) > 3:
        out.append(Route("Base first, then the arm", [(goal[0], start[1], start[2]), goal]))
    if other_goal is not None:
        out.append(Route("Other elbow (other IK answer)", [tuple(other_goal)]))
    for i, r in enumerate(out):
        r.color = COLORS[i % len(COLORS)]
        # drop repeated / useless waypoints
        wps = []
        cur = start
        for w in r.waypoints:
            if not _close(w, cur, 0.5):
                wps.append(w)
                cur = w
        r.waypoints = wps or [goal]
        r.poses = dense(cfg, start, r.waypoints)
        r.problems = SAFE.path_problems(cfg, r.poses)
    return out
