"""Pygame control dashboard for the CNC arm.

    python run_gui.py            # choose port in the window

23 Nov: only TWO control modes, and each one blocks the other:
  * JOYSTICKS     - the physical sticks on the Arduino move the arm; the PC
                    only watches (keys, on-screen sticks, IK and Play blocked).
  * KEYBOARD (PC) - keys / on-screen sticks move the arm, and the PC can send
                    it to a point (IK tab, Record tab). The physical sticks are
                    IGNORED by the board. Change mode only with these buttons.
If the PC link is lost the board stops and goes back to JOYSTICKS by itself.
The arm is drawn only if the pot readings make sense (seguridad.py), and the
path to a point is drawn before the move is confirmed.
Tab B (Target / IK) is loaded only if inverse_kinematics.py imports correctly
and config.ik_enabled is True. Tab C (Record) records poses and plays them back.
"""
from __future__ import annotations

import argparse
import math
import time
import traceback
from typing import Optional

import pygame

from . import config as C
from . import kinematics as K
from . import plantilla as T
from . import protocol as P
from . import secuencia as SEQ
from . import seguridad as SAFE
from . import rutas as RT
from . import widgets as W
from .inputs import ArduinoJoysticks, VirtualInput, InputFrame
from .robot import HardwareRobot, RobotBackend
from .visualization import ArmView

SIZE = (1280, 720)
TAB_MANUAL, TAB_IK, TAB_REC = 0, 1, 2
SRC_JOY, SRC_KEY = 0, 1          # the two control modes
PATH_COLOR = (255, 150, 60)      # planned path (orange)


def wrap(s: str, n: int):
    words, lines, cur = s.split(), [], ""
    for w in words:
        if cur and len(cur) + 1 + len(w) > n:
            lines.append(cur)
            cur = w
        else:
            cur = (cur + " " + w).strip()
    if cur:
        lines.append(cur)
    return lines


def load_ik(cfg: C.Config):
    """Import the optional IK module; never raises."""
    if not cfg.ik_enabled:
        return None, "IK disabled in config (ik_enabled = false)"
    try:
        from . import inverse_kinematics
        return inverse_kinematics, None
    except Exception as exc:          # broken / missing module: manual mode is unaffected
        return None, f"IK module failed to load: {exc}"


class App:
    def __init__(self, cfg: C.Config, headless: bool = False):
        pygame.init()
        W._fonts.clear()          # fonts die with pygame.quit()
        flags = 0 if headless else (pygame.SCALED | pygame.RESIZABLE)
        self.screen = pygame.display.set_mode(SIZE, flags)
        pygame.display.set_caption("BRAZO CNC - control dashboard")
        self.clock = pygame.time.Clock()
        self.cfg = cfg
        self.view = ArmView(cfg)
        self.ik, self.ik_error = load_ik(cfg)

        self.robot: Optional[RobotBackend] = None
        self.ports = HardwareRobot.ports()
        self.port_idx = 0

        self.virtual = VirtualInput()
        self.sources = [ArduinoJoysticks(), self.virtual]       # SRC_JOY, SRC_KEY
        self.source_idx = SRC_JOY
        self._mode_ok = False          # the board has confirmed KEYBOARD mode
        self.frame = InputFrame()
        self.pose_errs = []            # why the measured pose is not drawn (empty = OK)
        self._pose_bad_until = 0.0
        self.confirm_kind = "ik"       # what the confirm box is for: "ik" | "play"
        self.path_start = None         # pose where the current move started (to keep drawing its path)
        self.hist = RT.Historial()     # poses the arm has really been in (for "same way back")
        self.route_opts = []           # route alternatives shown in the confirm box
        self.route_sel = 0             # the one you picked
        self.route_grip = None         # gripper to set when the route arrives (go to a recorded point)
        self.route = None              # route being executed: dict(r=Route, i, t0)
        self.btn_opts = []

        self.tab = TAB_MANUAL
        self.ik_result = None
        self.ik_target = None
        self.ik_elbow_up = True
        self.confirm_open = False
        self.auto_pending = None       # joint target waiting for the board to enter AUTO
        self.auto_active = False
        self.auto_sent = None          # last target sent to the board
        self._last_mode_req = 0.0
        self.banner = ""
        self.running = True
        # grabar / reproducir (pestana C)
        self.puntos = []               # lista de SEQ.Punto
        self.play = None               # None = parado; dict con i, fase, t0 mientras reproduce
        self.play_loop = False

        self._build_widgets()

    # ================================================================ widgets
    def _build_widgets(self):
        B = W.Button
        self.btn_estop = B((1130, 6, 140, 38), "E-STOP", self.do_estop, W.BAD)
        self.btn_reset = B((1040, 6, 84, 38), "RESET", self.do_reset, W.WARN)
        self.btn_tab_manual = B((300, 8, 116, 34), "A: Drive", lambda: self.set_tab(TAB_MANUAL), W.ACCENT, toggle=True)
        self.btn_tab_ik = B((422, 8, 150, 34), "B: Target (IK)", lambda: self.set_tab(TAB_IK), W.PREVIEW, toggle=True)
        self.btn_tab_rec = B((578, 8, 116, 34), "C: Record", lambda: self.set_tab(TAB_REC), W.COMMANDED, toggle=True)

        # communication
        self.btn_port_prev = B((20, 86, 28, 28), "<", lambda: self.cycle_port(-1))
        self.btn_port_next = B((262, 86, 28, 28), ">", lambda: self.cycle_port(1))
        self.btn_port_refresh = B((296, 86, 36, 28), "R", self.refresh_ports)
        self.btn_connect = B((20, 120, 152, 30), "Connect", self.connect, W.OK)
        self.btn_disconnect = B((180, 120, 152, 30), "Disconnect", self.disconnect, W.WARN)

        # input sources
        self.btn_src = [
            B((20, 240, 152, 28), "JOYSTICKS", lambda: self.set_source(SRC_JOY), W.ACCENT, toggle=True),
            B((180, 240, 152, 28), "KEYBOARD (PC)", lambda: self.set_source(SRC_KEY), W.ACCENT, toggle=True),
        ]
        self.stick_l = W.VirtualStick((45, 290, 110, 110), "L", lambda x, y: self._virt(0, x, y))
        self.stick_r = W.VirtualStick((195, 290, 110, 110), "R", lambda x, y: self._virt(1, x, y))
        self.btn_grip = B((20, 448, 150, 24), "Gripper open/close", self.virtual.press_grip_toggle, W.COMMANDED)

        # four independent actuator controls (spring sliders)
        m = self.cfg.mapping
        self.sliders = []
        for i, (name, ax) in enumerate((("Base", m.base), ("Shoulder", m.shoulder),
                                        ("Elbow", m.elbow), ("Gripper", m.gripper))):
            s = W.SpringSlider((100, 518 + i * 46, 120, 18), name, lambda v, a=ax: self._slider(a, v))
            self.sliders.append((s, ax))

        # IK panel
        self.in_x = W.TextInput((960, 112, 80, 26), "150", "X")
        self.in_y = W.TextInput((1070, 112, 80, 26), "0", "Y")
        self.in_z = W.TextInput((1180, 112, 80, 26), "80", "Z")
        self.btn_use_cur = B((930, 146, 160, 26), "Use current pose", self.ik_from_current)
        self.btn_elbow = B((1096, 146, 164, 26), "Prefer elbow UP", self.toggle_elbow, W.ACCENT, toggle=True)
        self.btn_solve = B((930, 180, 160, 30), "Solve + preview", self.ik_solve, W.PREVIEW)
        self.btn_exec = B((1096, 180, 164, 30), "Move robot...", self.ik_execute_ask, W.OK)
        # plantilla del profesor (cm, origen en el centro de los rayos)
        self.in_tx = W.TextInput((960, 240, 56, 26), "0", "x")
        self.in_ty = W.TextInput((1046, 240, 56, 26), "15", "y")
        self.btn_go_xy = B((1112, 240, 148, 26), "Go to x,y (cm)", self.ik_from_plantilla_xy, W.PREVIEW)
        self.in_ang = W.TextInput((960, 272, 56, 26), "90", "ang")
        self.in_rad = W.TextInput((1046, 272, 56, 26), "15", "r")
        self.btn_go_ray = B((1112, 272, 148, 26), "Go to ray", self.ik_from_plantilla_ray, W.PREVIEW)
        self.btn_stop_auto = B((930, 492, 330, 30), "Stop AUTO / back to manual", self.stop_auto, W.WARN)
        self.btn_confirm = B((930, 470, 160, 36), "Confirm move", self.confirm_yes, W.OK)
        self.btn_cancel = B((1100, 470, 160, 36), "Cancel", self.ik_cancel_confirm, W.WARN)

        # grabar / reproducir
        self.btn_rec_add = B((930, 88, 160, 32), "Save point (P)", self.rec_add, W.COMMANDED)
        self.btn_rec_undo = B((1096, 88, 164, 32), "Delete last", self.rec_undo, W.WARN)
        self.btn_rec_clear = B((930, 126, 160, 26), "Delete all", self.rec_clear, W.BAD)
        self.in_pausa = W.TextInput((1180, 126, 80, 26), "0.5", "pause (s)")
        self.btn_play = B((930, 160, 160, 32), "Play...", self.play_ask, W.OK)
        self.btn_play_stop = B((1096, 160, 164, 32), "Stop", self.play_stop, W.WARN)
        self.btn_loop = B((930, 198, 160, 26), "Loop: OFF", self.toggle_loop, W.ACCENT, toggle=True)
        self.in_nombre = W.TextInput((990, 232, 110, 26), "mov1", "file", numeric=False)
        self.btn_file_save = B((1106, 232, 74, 26), "Save", self.rec_save, W.ACCENT)
        self.btn_file_load = B((1186, 232, 74, 26), "Load", self.rec_load, W.ACCENT)
        self.in_goto = W.TextInput((990, 264, 50, 26), "1", "point")
        self.btn_goto = B((1046, 264, 214, 26), "Go to point (choose way)...", self.rec_goto_ask, W.PREVIEW)

    def widgets(self):
        base = [self.btn_estop, self.btn_reset, self.btn_tab_manual, self.btn_tab_ik, self.btn_tab_rec,
                self.btn_port_prev, self.btn_port_next, self.btn_port_refresh,
                self.btn_connect, self.btn_disconnect, *self.btn_src, self.stick_l, self.stick_r,
                self.btn_grip, *[s for s, _ in self.sliders]]
        if self.tab == TAB_IK:
            base += [self.in_x, self.in_y, self.in_z, self.btn_use_cur, self.btn_elbow,
                     self.btn_solve, self.btn_exec, self.btn_stop_auto,
                     self.in_tx, self.in_ty, self.btn_go_xy, self.in_ang, self.in_rad, self.btn_go_ray]
        if self.tab == TAB_REC:
            base += self.rec_widgets()
        return base

    def rec_widgets(self):
        return [self.btn_rec_add, self.btn_rec_undo, self.btn_rec_clear, self.in_pausa, self.btn_play,
                self.btn_play_stop, self.btn_loop, self.in_nombre, self.btn_file_save, self.btn_file_load,
                self.in_goto, self.btn_goto]

    # ================================================================ actions
    def log(self, s):
        if self.robot:
            self.robot._log(s)
        else:
            self.banner = s

    def set_tab(self, t):
        if t != self.tab and (self.play is not None or (t == TAB_MANUAL and self.auto_active)):
            self.play_stop() if self.play is not None else self.stop_auto()
        self.tab = t

    def set_source(self, i):
        """Change the control mode (the ONLY way to change it)."""
        if i == self.source_idx:
            return
        self.confirm_open = False
        if self.play is not None:
            self.play = None
            self.log("playback stopped (mode changed)")
        self.auto_active = False
        self.auto_pending = None
        self.route = None
        self.source_idx = i
        self._mode_ok = False
        self.virtual.mouse_axes = [0.0] * 4
        if self.robot and self.robot.state.connected:
            self.robot.request_mode(P.MODE_MANUAL_PC if i == SRC_KEY else P.MODE_MANUAL_LOCAL)
            self._last_mode_req = time.time()
        self.log("KEYBOARD (PC) mode: physical joysticks blocked" if i == SRC_KEY
                 else "JOYSTICKS mode: PC keys and moves blocked")

    def keyboard_mode(self) -> bool:
        return self.source_idx == SRC_KEY

    def cycle_port(self, d):
        if self.ports:
            self.port_idx = (self.port_idx + d) % len(self.ports)

    def refresh_ports(self):
        self.ports = HardwareRobot.ports()
        self.port_idx = 0

    def connect(self):
        if self.robot and self.robot.state.connected:
            return
        if not self.ports:
            self.banner = "no serial ports found: plug in the Arduino and press R"
            return
        self.robot = HardwareRobot(self.cfg)
        self.robot.connect(self.ports[self.port_idx])
        self.auto_active = False
        self.auto_pending = None
        self._mode_ok = False
        self.pose_errs = []

    def disconnect(self):
        if self.robot:
            self.robot.disconnect()
        self.auto_active = False
        self.auto_pending = None

    def do_estop(self):
        if self.play is not None:
            self.play = None
            self.log("playback stopped (E-STOP)")
        self.route = None
        self.auto_active = False
        self.auto_pending = None
        if self.robot and self.robot.state.connected:
            self.robot.estop()
        else:
            self.banner = "E-STOP: not connected (use the hardware button / power switch)"

    def do_reset(self):
        if self.robot and self.robot.state.connected:
            self.robot.reset()

    def _virt(self, stick, x, y):
        self.virtual.mouse_axes[stick * 2] = x
        self.virtual.mouse_axes[stick * 2 + 1] = y

    def _slider(self, axis, v):
        self.virtual.mouse_axes[axis] = v

    # ---------------------------------------------------------------- IK
    def toggle_elbow(self):
        self.ik_elbow_up = not self.ik_elbow_up

    def current_pose(self):
        """Best available pose for display/IK seeding: (base, sh, el, source)."""
        r = self.robot
        if not r or not r.state.connected:
            return None
        s = r.state
        if self.pose_errs:
            return None                  # pots say nonsense: do not use this pose
        if s.sh_deg is not None and s.el_deg is not None:
            return s.base_cmd, s.sh_deg, s.el_deg, s.source
        return None

    def ik_from_current(self):
        p = self.current_pose()
        if p is None:
            self.log("current position unknown: " + (self.pose_errs[0] if self.pose_errs else "no pot feedback"))
            return
        x, y, z = K.tool_position(self.cfg, p[0], p[1], p[2])
        self.in_x.value, self.in_y.value, self.in_z.value = f"{x:.0f}", f"{y:.0f}", f"{z:.0f}"

    def ik_from_plantilla_xy(self):
        """x, y en cm de la plantilla -> rellena X, Y (mm) y resuelve. Z = la que haya escrita."""
        x, y = self.in_tx.number(), self.in_ty.number()
        if None in (x, y):
            self.log("template: x and y must be numbers (cm)")
            return
        a, r = T.xy_a_polar(x, y)
        self.in_ang.value, self.in_rad.value = f"{a:.1f}", f"{r:.1f}"
        self._solve_plantilla(x, y)

    def ik_from_plantilla_ray(self):
        """rayo (grados, 90 = central) + radio en cm -> rellena X, Y (mm) y resuelve."""
        a, r = self.in_ang.number(), self.in_rad.number()
        if None in (a, r):
            self.log("template: angle and radius must be numbers")
            return
        x, y = T.polar_a_xy(a, r)
        self.in_tx.value, self.in_ty.value = f"{x:.1f}", f"{y:.1f}"
        self._solve_plantilla(x, y)

    def _solve_plantilla(self, x, y):
        X, Y = T.a_robot(self.cfg, x, y)
        self.in_x.value, self.in_y.value = f"{X:.0f}", f"{Y:.0f}"
        self.ik_solve()

    def ik_solve(self):
        if self.ik is None:
            return
        x, y, z = self.in_x.number(), self.in_y.number(), self.in_z.number()
        if None in (x, y, z):
            self.ik_result = None
            self.log("IK: X, Y and Z must be numbers (mm)")
            return
        cur_base = self.robot.state.base_cmd if self.robot else None
        try:
            self.ik_result = self.ik.solve(self.cfg, x, y, z, prefer_elbow_up=self.ik_elbow_up,
                                           current_base_servo=cur_base)
            self.ik_target = (x, y, z)
            self.log("IK: " + self.ik_result.summary())
        except Exception as exc:              # IK bug must never break manual control
            self.ik_result = None
            self.ik_error = f"IK crashed: {exc}"
            traceback.print_exc()

    def can_execute(self):
        r = self.robot
        if self.ik_result is None or not self.ik_result.ok:
            return False, "solve a reachable target first"
        if not r or not r.state.connected:
            return False, "not connected"
        if r.state.estop:
            return False, "e-stop active: press RESET"
        if not (r.state.sh_feedback and r.state.el_feedback):
            return False, "needs shoulder + elbow pots: preview only on this robot"
        if not self.keyboard_mode():
            return False, "JOYSTICKS mode: press KEYBOARD (PC) to move from the PC"
        if self.pose_errs:
            return False, self.pose_errs[0]
        return True, ""

    def ik_execute_ask(self):
        ok, why = self.can_execute()
        if not ok:
            self.log("cannot move: " + why)
            return
        sol = self.ik_result.solution
        other = next((a for a in self.ik_result.alternatives if a.valid), None)
        self.open_route_choice("ik", (sol.base_servo_deg, sol.shoulder_deg, sol.elbow_deg),
                               (other.base_servo_deg, other.shoulder_deg, other.elbow_deg) if other else None, None)

    # ---------------------------------------------------------------- route alternatives
    def open_route_choice(self, kind, goal, other_goal=None, grip=None):
        """Show the ways to reach `goal` in the drawing + the confirm box; you pick one."""
        p = self.current_pose()
        if p is None:
            self.log("cannot move: current position unknown")
            return
        try:
            self.route_opts = RT.options(self.cfg, p[:3], goal, other_goal, self.hist)
        except Exception as exc:
            traceback.print_exc()
            self.route_opts = [RT.Route("Direct", [tuple(goal)])]
            self.log(f"route options failed ({exc}): only Direct")
        ok = [i for i, r in enumerate(self.route_opts) if not r.problems]
        self.route_sel = ok[0] if ok else 0
        self.route_grip = grip
        B = W.Button
        self.btn_opts = [B((930, 146 + i * 30, 330, 26), f"{i + 1}. {r.name}" + ("  (!)" if r.problems else ""),
                           lambda i=i: self.select_route(i), r.color, toggle=True)
                         for i, r in enumerate(self.route_opts)]
        self.confirm_kind = kind
        self.confirm_open = True

    def select_route(self, i):
        if 0 <= i < len(self.route_opts):
            self.route_sel = i

    def route_start(self, route, grip=None):
        if self.play is not None:
            self.play = None
        p = self.current_pose()
        self.path_start = p[:3] if p else None
        keep = self.robot.state.grip_cmd
        self.route = {"r": route, "i": 0, "t0": time.time(), "grip": grip, "keep": keep}
        self.auto_pending = (*route.waypoints[0], keep)
        if self.robot.state.mode != P.MODE_AUTO:
            self.robot.request_mode(P.MODE_AUTO)
            self._last_mode_req = time.time()
        self.log(f"moving: {route.name} ({len(route.waypoints)} step{'s' if len(route.waypoints) > 1 else ''})")

    def route_tick(self):
        rt = self.route
        if rt is None:
            return
        if self.auto_pending is None and not self.auto_active:
            self.route = None
            self.log("move stopped (the arm left AUTO)")
            return
        if self.auto_pending is not None:
            return
        s = self.robot.state
        wps = rt["r"].waypoints
        wp = wps[rt["i"]]
        last = rt["i"] == len(wps) - 1
        timeout = time.time() - rt["t0"] > SEQ.TIEMPO_MAX_PUNTO
        if last:
            done = self.auto_reached()
        else:
            near = (s.sh_deg is not None and s.el_deg is not None and abs(s.base_cmd - wp[0]) <= 3
                    and abs(s.sh_deg - wp[1]) <= 5 and abs(s.el_deg - wp[2]) <= 5)
            done = near or self.auto_reached()
        if not (done or timeout):
            return
        if timeout:
            self.log(f"step {rt['i'] + 1}: not fully reached in {SEQ.TIEMPO_MAX_PUNTO:.0f} s, going on")
        if not last:
            rt["i"] += 1
            rt["t0"] = time.time()
            self.auto_pending = (*wps[rt["i"]], rt["keep"])
            return
        if rt["grip"] is not None and abs(rt["grip"] - self.auto_sent[3]) > 1.0:
            self.auto_sent = (*self.auto_sent[:3], rt["grip"])
            self.robot.send_target(*self.auto_sent)
        self.route = None
        self.log("arrived")

    def ik_cancel_confirm(self):
        self.confirm_open = False

    def confirm_yes(self):
        if self.confirm_kind == "play":
            self.confirm_open = False
            self.play_start()
        elif self.confirm_kind == "goto":
            self.confirm_open = False
            ok, why = self.can_play(need_points=False)
            if not ok:
                self.log("cannot move: " + why)
                return
            self.route_start(self.route_opts[self.route_sel], self.route_grip)
        else:
            self.ik_execute_confirm()

    def ik_execute_confirm(self):
        self.confirm_open = False
        ok, why = self.can_execute()
        if not ok:
            self.log("cannot move: " + why)
            return
        if not self.route_opts or self.confirm_kind != "ik":
            s = self.ik_result.solution
            self.route_opts = [RT.Route("Direct", [(s.base_servo_deg, s.shoulder_deg, s.elbow_deg)])]
            self.route_sel = 0
        self.route_start(self.route_opts[self.route_sel])

    def stop_auto(self):
        self.auto_active = False
        self.auto_pending = None
        self.route = None
        if self.robot and self.robot.state.connected:
            self.robot.request_mode(P.MODE_MANUAL_PC if self.sources[self.source_idx].drives_pc_mode
                                    else P.MODE_MANUAL_LOCAL)
        self.log("AUTO stopped -> manual")

    def auto_reached(self) -> bool:
        """True only when the board reports 'reached' for the target WE sent
        (not for the hold-position target it uses right after entering AUTO)."""
        if not (self.auto_active and self.robot and self.auto_sent):
            return False
        s = self.robot.state
        if s.sh_tgt is None or s.el_tgt is None:
            return False
        return s.reached and abs(s.sh_tgt - self.auto_sent[1]) < 0.3 and abs(s.el_tgt - self.auto_sent[2]) < 0.3

    # ---------------------------------------------------------------- grabar / reproducir
    def rec_add(self):
        """Guarda la postura actual del brazo (la que sale en LIVE DATA) como un punto nuevo."""
        if self.play is not None:
            self.log("cannot record while playing")
            return
        p = self.current_pose()
        if p is None:
            self.log("record: " + (self.pose_errs[0] if self.pose_errs
                                   else "connect the arm first; the pots are needed"))
            return
        pt = SEQ.Punto(round(p[0], 1), round(p[1], 1), round(p[2], 1), round(self.robot.state.grip_cmd, 1))
        self.puntos.append(pt)
        self.log(f"point {len(self.puntos)} saved: {pt.texto()}")

    def rec_undo(self):
        if self.puntos and self.play is None:
            self.puntos.pop()
            self.log(f"last point deleted ({len(self.puntos)} left)")

    def rec_clear(self):
        if self.play is None:
            self.puntos = []
            self.log("sequence deleted")

    def toggle_loop(self):
        self.play_loop = not self.play_loop

    def rec_save(self):
        if not self.puntos:
            self.log("no points to save")
            return
        try:
            ruta = SEQ.guardar(self.in_nombre.value, self.puntos, self._pausa())
            self.log(f"saved to {ruta}")
        except Exception as exc:
            self.log(f"could not save: {exc}")

    def rec_load(self):
        if self.play is not None:
            return
        try:
            self.puntos, pausa = SEQ.cargar(self.in_nombre.value)
            self.in_pausa.value = f"{pausa:g}"
            self.log(f"loaded '{SEQ.nombre_valido(self.in_nombre.value)}': {len(self.puntos)} points")
        except FileNotFoundError:
            hay = ", ".join(SEQ.listar()) or "none"
            self.log(f"'{SEQ.nombre_valido(self.in_nombre.value)}' does not exist. Saved: {hay}")
        except Exception as exc:
            self.log(f"could not load: {exc}")

    def _pausa(self):
        v = self.in_pausa.number()
        return max(0.0, v) if v is not None else 0.5

    def can_play(self, need_points=True):
        r = self.robot
        if need_points and not self.puntos:
            return False, "record some points first"
        if not r or not r.state.connected:
            return False, "not connected"
        if r.state.estop:
            return False, "e-stop active: press RESET"
        if not (r.state.sh_feedback and r.state.el_feedback):
            return False, "needs shoulder + elbow pots"
        if not self.keyboard_mode():
            return False, "JOYSTICKS mode: press KEYBOARD (PC) to play"
        if self.pose_errs:
            return False, self.pose_errs[0]
        return True, ""

    def play_ask(self):
        """Play button: first show the path through all the points, then confirm."""
        ok, why = self.can_play()
        if not ok:
            self.log("cannot play: " + why)
            return
        self.confirm_kind = "play"
        self.confirm_open = True

    def rec_goto_ask(self):
        """Go to ONE recorded point: shows the ways (incl. 'same way back') and you pick one."""
        ok, why = self.can_play(need_points=False)
        if not ok:
            self.log("cannot move: " + why)
            return
        n = self.in_goto.number()
        if n is None or not (1 <= int(n) <= len(self.puntos)):
            self.log(f"go to point: write a number 1..{len(self.puntos)}")
            return
        q = self.puntos[int(n) - 1]
        self.goto_index = int(n) - 1
        self.open_route_choice("goto", (q.base, q.hombro, q.codo), None, q.pinza)

    def play_start(self):
        ok, why = self.can_play()
        if not ok:
            self.log("cannot play: " + why)
            return
        self.route = None
        self.confirm_open = False
        self.path_start = self.current_pose()[:3]
        self.play = {"i": 0, "fase": "ir", "t0": time.time(), "vuelta": 1}
        self._play_goto(0)
        self.log(f"playing {len(self.puntos)} points" + (" in a loop" if self.play_loop else ""))

    def play_stop(self):
        if self.play is not None:
            self.play = None
            self.log("playback stopped")
        self.stop_auto()

    def _play_goto(self, i):
        """Manda el brazo al punto i. La pinza se queda como esta: se mueve al llegar."""
        p = self.puntos[i]
        grip = self.auto_sent[3] if (self.auto_active and self.auto_sent) else self.robot.state.grip_cmd
        self.play.update(i=i, fase="ir", t0=time.time())
        self.auto_pending = (p.base, p.hombro, p.codo, grip)
        if self.robot.state.mode != P.MODE_AUTO:
            self.robot.request_mode(P.MODE_AUTO)
            self._last_mode_req = time.time()

    def play_tick(self):
        pl = self.play
        if pl is None:
            return
        if self.auto_pending is None and not self.auto_active:
            # AUTO cancelado: joystick, E-STOP, se perdio la GUI...
            self.play = None
            self.log("playback stopped (the arm left AUTO)")
            return
        if self.auto_pending is not None:
            return                                     # esperando a que la placa entre en AUTO
        now = time.time()
        p = self.puntos[pl["i"]]
        if pl["fase"] == "ir":
            timeout = now - pl["t0"] > SEQ.TIEMPO_MAX_PUNTO
            if not (self.auto_reached() or timeout):
                return
            if timeout:
                self.log(f"point {pl['i'] + 1}: not fully reached in {SEQ.TIEMPO_MAX_PUNTO:.0f} s, moving on")
            if abs(p.pinza - self.auto_sent[3]) > 1.0:  # ahora abre / cierra la pinza
                self.auto_sent = (self.auto_sent[0], self.auto_sent[1], self.auto_sent[2], p.pinza)
                self.robot.send_target(*self.auto_sent)
                pl.update(fase="pinza", t0=now)
            else:
                pl.update(fase="pausa", t0=now)
        elif pl["fase"] == "pinza":
            t = now - pl["t0"]
            llego = abs(self.robot.state.grip_cmd - p.pinza) <= 1.0
            if t >= SEQ.TIEMPO_PINZA and (llego or t > 3.0):
                pl.update(fase="pausa", t0=now)
        elif pl["fase"] == "pausa":
            if now - pl["t0"] < self._pausa():
                return
            nxt = pl["i"] + 1
            if nxt >= len(self.puntos):
                if not self.play_loop:
                    self.play = None
                    self.log("playback finished")
                    self.stop_auto()
                    return
                nxt = 0
                pl["vuelta"] += 1
            self._play_goto(nxt)

    # ================================================================ loop
    def _ensure_mode(self, mode):
        r = self.robot
        if r.state.mode != mode and time.time() - self._last_mode_req > 0.5:
            r.request_mode(mode)
            self._last_mode_req = time.time()

    def update_pose_check(self):
        """Decide whether the pose from the pots can be drawn / used (seguridad.py)."""
        r = self.robot
        if not r or not r.state.connected:
            self.pose_errs = []
            return
        s = r.state
        if not (s.sh_feedback and s.el_feedback):
            self.pose_errs = []          # robot without pots: drawn grey as 'unknown'
            return
        errs = SAFE.check_pose(self.cfg, s.sh_raw, s.el_raw, s.sh_deg, s.el_deg, s.base_cmd, s.faults)
        now = time.time()
        if errs:
            if not self.pose_errs:
                self.log("POSE NOT VALID: " + errs[0])
            self.pose_errs = errs
            self._pose_bad_until = now + self.cfg.checks.error_hold_s
        elif self.pose_errs and now >= self._pose_bad_until:
            self.pose_errs = []
            self.log("pots OK again")

    def control_tick(self):
        src = self.sources[self.source_idx]
        if src is self.virtual:
            self.virtual.keyboard_enabled = not any(isinstance(w, W.TextInput) and w.focused for w in self.widgets())
            self.frame = self.virtual.read()
        else:
            self.frame = InputFrame()      # JOYSTICKS mode: the PC sends nothing that moves the arm
        r = self.robot
        if not r or not r.state.connected:
            return
        self.update_pose_check()
        p = self.current_pose()
        if p is not None and r.state.sh_deg is not None:
            self.hist.add(p[:3])
        if self.frame.estop:
            self.do_estop()
        # the board left KEYBOARD mode by itself (PC link lost): follow it, do not fight it
        if self.keyboard_mode() and r.state.data_age <= self.cfg.serial.stale_telemetry_s:
            if r.state.mode in (P.MODE_MANUAL_PC, P.MODE_AUTO):
                self._mode_ok = True
            elif self._mode_ok:
                self.play = None
                self.auto_active = False
                self.auto_pending = None
                self.confirm_open = False
                self.source_idx = SRC_JOY
                self._mode_ok = False
                self.log("board went back to JOYSTICKS mode (PC link lost?). Press KEYBOARD (PC) to take control")

        if self.auto_pending is not None or self.auto_active:
            deflected = any(abs(a) > self.cfg.mapping.deadzone for a in self.frame.axes) and src.drives_pc_mode
            if deflected:                                  # operator takes over with the keys: manual wins
                self.log("key / on-screen stick moved -> move cancelled, keyboard control")
                self.stop_auto()
            elif self.auto_pending is not None:
                if r.state.mode == P.MODE_AUTO:
                    r.send_target(*self.auto_pending)
                    self.auto_sent = self.auto_pending
                    self.auto_pending = None
                    self.auto_active = True
                elif time.time() - self._last_mode_req > 1.5:
                    self.log("board did not enter AUTO (see messages)")
                    self.auto_pending = None
            elif r.state.mode != P.MODE_AUTO:
                self.auto_active = False
                self.log("AUTO ended by the board (override, link loss or fault)")
        else:
            if src.drives_pc_mode:
                self._ensure_mode(P.MODE_MANUAL_PC)
                r.set_pc_axes(self.frame.axes, self.frame.buttons)
            else:
                self._ensure_mode(P.MODE_MANUAL_LOCAL)
        self.play_tick()
        self.route_tick()
        r.update()

    def handle_events(self):
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                self.running = False
            if self.confirm_open:
                self.btn_confirm.handle(ev)
                self.btn_cancel.handle(ev)
                if self.confirm_kind != "play":
                    for b in self.btn_opts:
                        b.handle(ev)
                if ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE:
                    self.confirm_open = False
                elif ev.type == pygame.KEYDOWN and pygame.K_1 <= ev.key <= pygame.K_9:
                    self.select_route(ev.key - pygame.K_1)
                continue
            typing = any(isinstance(w, W.TextInput) and w.focused for w in self.widgets())
            if ev.type == pygame.KEYDOWN and not typing:
                if ev.key == pygame.K_SPACE:
                    self.do_estop()
                elif ev.key == pygame.K_g:
                    self.virtual.press_grip_toggle()
                elif ev.key == pygame.K_p:
                    self.rec_add()
            for w in self.widgets():
                if w.handle(ev):
                    break

    def update_widget_states(self):
        connected = bool(self.robot and self.robot.state.connected)
        self.btn_tab_manual.active = self.tab == TAB_MANUAL
        self.btn_tab_ik.active = self.tab == TAB_IK
        self.btn_tab_rec.active = self.tab == TAB_REC
        self.btn_connect.enabled = not connected
        self.btn_disconnect.enabled = connected
        for b in (self.btn_port_prev, self.btn_port_next, self.btn_port_refresh):
            b.enabled = not connected
        for i, b in enumerate(self.btn_src):
            b.active = i == self.source_idx
        virt = self.source_idx == SRC_KEY
        for w in (self.stick_l, self.stick_r, self.btn_grip, *[s for s, _ in self.sliders]):
            w.enabled = virt and not self.auto_active
        # what the sticks display: the active source as seen by the board
        if self.source_idx == SRC_JOY and connected:
            ax = self.robot.state.axes
        else:
            ax = self.frame.axes
        self.stick_l.show_x, self.stick_l.show_y = ax[0], ax[1]
        self.stick_r.show_x, self.stick_r.show_y = ax[2], ax[3]
        self.stick_l.deadzone = self.stick_r.deadzone = self.cfg.mapping.deadzone
        for s, a in self.sliders:
            s.show = ax[a]
        self.btn_elbow.active = self.ik_elbow_up
        self.btn_elbow.label = "Prefer elbow UP" if self.ik_elbow_up else "Prefer elbow DOWN"
        for w in (self.btn_solve, self.btn_use_cur, self.btn_elbow, self.in_x, self.in_y, self.in_z,
                  self.in_tx, self.in_ty, self.btn_go_xy, self.in_ang, self.in_rad, self.btn_go_ray):
            w.enabled = self.ik is not None
        self.btn_exec.enabled = self.can_execute()[0] and not self.auto_active
        self.btn_stop_auto.enabled = self.auto_active or self.auto_pending is not None
        playing = self.play is not None
        self.btn_rec_add.enabled = connected and not playing
        self.btn_rec_undo.enabled = self.btn_rec_clear.enabled = bool(self.puntos) and not playing
        self.btn_play.enabled = self.can_play()[0] and not playing and not self.auto_active
        self.btn_play_stop.enabled = playing
        self.btn_goto.enabled = self.can_play()[0] and not playing and not self.auto_active
        for i, b in enumerate(self.btn_opts):
            b.active = i == self.route_sel
        self.btn_file_save.enabled = bool(self.puntos)
        self.btn_file_load.enabled = not playing
        self.btn_loop.active = self.play_loop
        self.btn_loop.label = "Loop: ON" if self.play_loop else "Loop: OFF"

    def run(self, max_frames: Optional[int] = None):
        n = 0
        while self.running:
            self.handle_events()
            self.control_tick()
            self.update_widget_states()
            self.draw()
            pygame.display.flip()
            self.clock.tick(60)
            n += 1
            if max_frames and n >= max_frames:
                break
        if self.robot:
            self.robot.disconnect()
        pygame.quit()

    # ================================================================ planned path
    def planned_route(self):
        """Path the arm WILL follow (drawn before and during the move).
        Returns dict(segs=[[pose...]...], active=index or None, problems=[...]) or None."""
        moving = self.auto_active or self.auto_pending is not None
        start = self.path_start if (moving or self.play is not None) and self.path_start else None
        if start is None:
            p = self.current_pose()
            if p is None:
                return None
            start = p[:3]
        try:
            if self.tab == TAB_REC and self.puntos:
                goals = [(q.base, q.hombro, q.codo) for q in self.puntos]
                segs = SAFE.plan_route(self.cfg, start, goals)
                active = self.play["i"] if self.play is not None else None
                if self.play is not None and self.play.get("vuelta", 1) > 1:
                    segs[0] = SAFE.plan_path(self.cfg, goals[-1], goals[0])   # loop: last -> first
            elif self.tab == TAB_IK and self.ik_result is not None and self.ik_result.ok \
                    and self.ik_result.solution is not None:
                sol = self.ik_result.solution
                segs = [SAFE.plan_path(self.cfg, start, (sol.base_servo_deg, sol.shoulder_deg, sol.elbow_deg))]
                active = 0 if moving else None
            else:
                return None
        except Exception:                       # drawing a path must never break the GUI
            traceback.print_exc()
            return None
        probs = []
        for seg in segs:
            for pr in SAFE.path_problems(self.cfg, seg):
                if pr not in probs:
                    probs.append(pr)
        return {"segs": segs, "active": active, "problems": probs}

    def path_items(self):
        """What to draw as paths: ([(poses, colour, width)], problems of the main one)."""
        if self.confirm_open and self.confirm_kind in ("ik", "goto") and self.route_opts:
            items = [(r.poses, r.color, 4 if i == self.route_sel else 1) for i, r in enumerate(self.route_opts)]
            items.sort(key=lambda it: it[2])                   # selected on top
            return items, self.route_opts[self.route_sel].problems
        if self.route is not None and self.path_start is not None:
            r = self.route["r"]
            return [(r.poses, r.color, 3)], r.problems
        route = self.planned_route()
        if not route:
            return [], []
        col = W.BAD if route["problems"] else PATH_COLOR
        act = route["active"]
        items = []
        for k, seg in enumerate(route["segs"]):
            w = 3 if act is None or k == act else 1
            c = col if act is None or k >= act else (120, 90, 60)
            items.append((seg, c, w))
        return items, route["problems"]

    # ================================================================ drawing
    def draw(self):
        sc = self.screen
        sc.fill(W.BG)
        self.draw_top_bar(sc)
        self.draw_comm(sc)
        self.draw_inputs(sc)
        self.draw_actuators(sc)
        self.draw_arm(sc)
        self.draw_telemetry(sc)
        if self.tab == TAB_REC:
            self.draw_rec(sc)
        else:
            self.draw_ik(sc)
        self.draw_log(sc)
        if self.confirm_open:
            self.draw_confirm(sc)

    def draw_top_bar(self, sc):
        pygame.draw.rect(sc, (30, 34, 41), (0, 0, SIZE[0], 50))
        W.text(sc, "BRAZO CNC", (14, 8), W.TEXT, 20, True)
        W.text(sc, "joysticks + GUI + optional IK", (14, 30), W.MUTED, 12)
        for b in (self.btn_tab_manual, self.btn_tab_ik, self.btn_tab_rec, self.btn_reset, self.btn_estop):
            b.draw(sc)
        r = self.robot
        if r and r.state.connected:
            s = r.state
            if s.data_age > self.cfg.serial.stale_telemetry_s:
                badge, col = "NO DATA FROM BOARD", W.BAD
            else:
                badge, col = "HARDWARE", W.OK
            W.text(sc, badge, (706, 8), col, 15, True)
            W.text(sc, P.MODE_NAMES.get(s.mode, "?") + ("   |   E-STOP ACTIVE" if s.estop else ""),
                   (706, 28), W.BAD if s.estop else W.TEXT, 13)
        else:
            W.text(sc, "NOT CONNECTED", (706, 16), W.MUTED, 15, True)

    def draw_comm(self, sc):
        rect = pygame.Rect(10, 58, 330, 150)
        W.panel(sc, rect, "COMMUNICATION")
        port = self.ports[self.port_idx] if self.ports else "(no ports found)"
        pygame.draw.rect(sc, (20, 22, 27), (52, 86, 206, 28), border_radius=5)
        W.text(sc, port, (155, 100), W.TEXT, 14, anchor="center")
        for b in (self.btn_port_prev, self.btn_port_next, self.btn_port_refresh,
                  self.btn_connect, self.btn_disconnect):
            b.draw(sc)
        st = self.robot.state.status if self.robot else (self.banner or "disconnected")
        ok = self.robot and self.robot.state.connected and "no status" not in st and "error" not in st
        W.text(sc, st[:46], (20, 158), W.OK if ok else W.WARN, 13)
        if self.robot and self.robot.state.connected:
            W.text(sc, f"{self.cfg.serial.baud} baud   last status {self.robot.state.data_age * 1000:.0f} ms ago",
                   (20, 178), W.MUTED, 12)
        elif self.banner and self.robot:
            W.text(sc, self.banner[:48], (20, 178), W.WARN, 12)

    def draw_inputs(self, sc):
        rect = pygame.Rect(10, 214, 330, 262)
        W.panel(sc, rect, "CONTROL MODE  (one blocks the other)")
        for b in self.btn_src:
            b.draw(sc)
        if self.keyboard_mode():
            desc, col = "PC keys move the arm. Physical joysticks BLOCKED", W.OK
        else:
            desc, col = "Physical joysticks move the arm. PC keys BLOCKED", W.OK
        r = self.robot
        if r and r.state.connected and r.state.data_age <= self.cfg.serial.stale_telemetry_s:
            want = (P.MODE_MANUAL_PC, P.MODE_AUTO) if self.keyboard_mode() else (P.MODE_MANUAL_LOCAL,)
            if r.state.mode not in want:
                desc, col = "waiting for the board to change mode...", W.WARN
        W.text(sc, desc[:52], (20, 274), col, 12)
        self.stick_l.draw(sc)
        self.stick_r.draw(sc)
        self.btn_grip.draw(sc)
        m = self.cfg.mapping
        names = {m.base: "base", m.shoulder: "shoulder", m.gripper: "gripper", m.elbow: "elbow"}
        W.text(sc, f"X {names.get(0, '-')}, Y {names.get(1, '-')}", (100, 434), W.MUTED, 11, anchor="midtop")
        W.text(sc, f"X {names.get(2, '-')}, Y {names.get(3, '-')}", (250, 434), W.MUTED, 11, anchor="midtop")
        if self.source_idx == SRC_KEY:
            W.text(sc, "keys: WASD + arrows, Shift fine, G grip", (178, 452), W.MUTED, 10)
            W.text(sc, "Space = E-STOP", (178, 464), W.BAD, 10)
        else:
            W.text(sc, "IK / Play need KEYBOARD mode", (178, 452), W.MUTED, 10)
            W.text(sc, "Space = E-STOP", (178, 464), W.BAD, 10)

    def draw_actuators(self, sc):
        """Each actuator: its control slider, and its ANGLE in big numbers (23 Nov)."""
        rect = pygame.Rect(10, 482, 330, 228)
        W.panel(sc, rect, "ACTUATORS   control | angle")
        s = self.robot.state if self.robot and self.robot.state.connected else None
        c = self.cfg
        for i, (sl, ax) in enumerate(self.sliders):
            sl.draw(sc)
            y = sl.rect.y
            pos = (330, y - 3)
            if s is None:
                W.text(sc, "-", pos, W.MUTED, 18, True, anchor="topright")
                continue
            if i == 0:
                W.text(sc, f"{s.base_cmd:.0f}\u00b0", pos, W.COMMANDED, 20, True, anchor="topright")
                W.text(sc, "servo (commanded)", (100, y + 20), W.MUTED, 11)
            elif i in (1, 2):
                name = "shoulder" if i == 1 else "elbow"
                pwm = s.sh_pwm if i == 1 else s.el_pwm
                deg = s.sh_deg if i == 1 else s.el_deg
                raw = s.sh_raw if i == 1 else s.el_raw
                d = "UP" if pwm > 0 else ("DOWN" if pwm < 0 else "stop")
                bad = SAFE.pot_error(c, name, raw) if (s.sh_feedback and s.el_feedback) else None
                if deg is None:
                    W.text(sc, "no pot", pos, W.UNKNOWN, 16, True, anchor="topright")
                elif bad or any(name.upper() in e for e in self.pose_errs):
                    W.text(sc, "POT ERR", pos, W.BAD, 18, True, anchor="topright")
                else:
                    W.text(sc, f"{deg:.1f}\u00b0", pos, W.MEASURED, 20, True, anchor="topright")
                W.text(sc, f"PWM {pwm:+4d} {d}" + (f"   pot {raw}" if raw is not None else ""),
                       (100, y + 20), W.BAD if bad else W.MUTED, 11)
            else:
                op = K.grip_opening(c, s.grip_cmd)
                W.text(sc, f"{s.grip_cmd:.0f}\u00b0", pos, W.COMMANDED, 20, True, anchor="topright")
                W.text(sc, f"servo, {op * 100:.0f}% open (commanded)", (100, y + 20), W.MUTED, 11)

    def _layers(self):
        """Pose layers for the views. First layer = main pose."""
        layers_side, layers_top = [], []
        r = self.robot
        note = ""
        if r and r.state.connected:
            s = r.state
            if self.pose_errs:
                main = None                          # pots say nonsense: do NOT draw an invented arm
                note = "- POSE NOT VALID (not drawn)"
            elif s.sh_deg is not None and s.el_deg is not None:
                main = {"sh": s.sh_deg, "el": s.el_deg, "base": s.base_cmd, "color": W.MEASURED, "width": 7}
                note = "- MEASURED (pots), base/gripper commanded"
            else:
                main = {"sh": s.sh_deg if s.sh_deg is not None else 60.0,
                        "el": s.el_deg if s.el_deg is not None else 0.0,
                        "base": s.base_cmd, "color": W.UNKNOWN, "dashed": True, "width": 4}
                note = "- NO FEEDBACK: pose unknown (drawn at nominal angles)"
            if main is not None:
                layers_side.append(main)
                layers_top.append(main)
            if main is not None and s.mode == P.MODE_AUTO and s.sh_tgt is not None and s.el_tgt is not None:
                tgt = {"sh": s.sh_tgt, "el": s.el_tgt, "base": (self.auto_target_base()), "color": W.COMMANDED,
                       "dashed": True, "width": 3}
                layers_side.append(tgt)
                layers_top.append(tgt)
        if self.tab == TAB_IK and self.ik_result is not None and self.ik_result.solution is not None:
            sol = self.ik_result.solution
            pv = {"sh": sol.shoulder_deg, "el": sol.elbow_deg, "base": sol.base_servo_deg,
                  "color": W.PREVIEW if self.ik_result.ok else W.BAD, "dashed": True, "width": 3}
            if not layers_side:
                layers_side.append(pv)
                layers_top.append(pv)
            else:
                layers_side.append(pv)
                layers_top.append(pv)
        return layers_side, layers_top, note

    def auto_target_base(self):
        if self.play is not None and self.auto_sent:
            return self.auto_sent[0]
        if self.ik_result is not None and self.ik_result.solution is not None:
            return self.ik_result.solution.base_servo_deg
        return self.robot.state.base_cmd

    def draw_arm(self, sc):
        side = pygame.Rect(348, 58, 560, 400)
        top = pygame.Rect(348, 464, 230, 246)
        ls, lt, note = self._layers()
        s = self.robot.state if self.robot and self.robot.state.connected else None
        op = K.grip_opening(self.cfg, s.grip_cmd) if s else 0.5
        items, probs = ([], []) if self.pose_errs else self.path_items()
        paths_side, paths_top = [], []
        for seg, c, w in items:
            pts = SAFE.tool_points(self.cfg, seg)
            paths_side.append(([(math.hypot(x, y), z) for x, y, z in pts], c, w))
            paths_top.append(([(x, y) for x, y, _ in pts], c, w))
        if items:
            # a few faint "ghost" arms along the main (thickest) path
            seg = max(items, key=lambda it: it[2])[0]
            for g in (seg[len(seg) // 3], seg[2 * len(seg) // 3]):
                ls.append({"sh": g[1], "el": g[2], "base": g[0], "color": (150, 100, 55), "dashed": True, "width": 2})
        route = {"problems": probs} if items else None
        if ls or self.pose_errs:
            self.view.draw_side(sc, side, ls, op, W.COMMANDED, note, paths=paths_side)
        else:
            W.panel(sc, side, "SIDE VIEW (arm plane)")
            W.text(sc, "Connect to the Arduino", side.center, W.MUTED, 16, anchor="center")
        tgt_xy = None
        if self.tab == TAB_IK and self.ik_target is not None:
            r_t = math.hypot(self.ik_target[0], self.ik_target[1])
            self.view.mark_target_side(sc, side, r_t, self.ik_target[2])
            tgt_xy = self.ik_target[:2]
        self.view.draw_top(sc, top, lt, tgt_xy, show_plantilla=True, paths=paths_top)
        if self.pose_errs:
            self.draw_pose_error(sc, side)
        elif route and route["problems"]:
            for i, pr in enumerate(route["problems"][:2]):
                W.text(sc, "! PATH: " + pr, (side.x + 12, side.bottom - 44 + i * 16), W.BAD, 12, True)
        # legend
        y = side.y + 26
        for label, col in (("reachable area", (55, 95, 75)), ("measured (pots)", W.MEASURED),
                           ("AUTO target", W.COMMANDED), ("IK preview", W.PREVIEW), ("planned path", PATH_COLOR),
                           ("unknown", W.UNKNOWN)):
            pygame.draw.line(sc, col, (side.right - 150, y + 7), (side.right - 128, y + 7), 4)
            W.text(sc, label, (side.right - 122, y), W.TEXT, 12)
            y += 17

    def draw_pose_error(self, sc, side):
        """Big red box instead of the arm when the pot readings make no sense."""
        box = pygame.Rect(side.x + 30, side.y + 120, side.w - 60, 34 + 34 * min(3, len(self.pose_errs)) + 40)
        pygame.draw.rect(sc, (60, 24, 26), box, border_radius=8)
        pygame.draw.rect(sc, W.BAD, box, 2, border_radius=8)
        W.text(sc, "ERROR: pot readings not valid - arm NOT drawn", (box.x + 14, box.y + 10), W.BAD, 15, True)
        y = box.y + 38
        for e in self.pose_errs[:3]:
            for part in wrap(e, 66)[:2]:
                W.text(sc, part, (box.x + 14, y), W.TEXT, 13)
                y += 16
            y += 2
        W.text(sc, "The board stops a motor with a bad pot. IK, Play and Save point blocked.",
               (box.x + 14, box.bottom - 24), W.MUTED, 11)

    def draw_telemetry(self, sc):
        rect = pygame.Rect(584, 464, 324, 246)
        W.panel(sc, rect, "LIVE DATA")
        r = self.robot
        if not r or not r.state.connected:
            W.text(sc, "-", (rect.x + 12, rect.y + 30), W.MUTED)
            return
        s = r.state
        src = "SENSOR"
        fmt = lambda v, f="{:.1f}": "-" if v is None else f.format(v)
        rows = [
            ("data source", src if (s.sh_feedback or s.el_feedback) else src + " (no pots)"),
            ("shoulder raw / deg", f"{fmt(s.sh_raw, '{}')} / {fmt(s.sh_deg)}"),
            ("shoulder target / PWM", f"{fmt(s.sh_tgt)} / {s.sh_pwm:+d}"),
            ("elbow raw / deg", f"{fmt(s.el_raw, '{}')} / {fmt(s.el_deg)}"),
            ("elbow target / PWM", f"{fmt(s.el_tgt)} / {s.el_pwm:+d}"),
            ("base servo (cmd)", f"{s.base_cmd:.1f}"),
            ("gripper servo (cmd)", f"{s.grip_cmd:.1f}"),
        ]
        p = self.current_pose()
        if p:
            x, y, z = K.tool_position(self.cfg, p[0], p[1], p[2])
            rows.append(("tool XYZ (FK) mm", f"{x:.0f}, {y:.0f}, {z:.0f}"))
            px, py = T.desde_robot(self.cfg, x, y)
            pa, pr = T.xy_a_polar(px, py)
            rows.append(("tip on template", f"x {px:.1f} y {py:.1f} cm, ray {pa:.0f}"))
        if s.mode == P.MODE_AUTO:
            rows.append(("AUTO", "target reached" if self.auto_reached()
                         else ("holding" if not self.auto_active else "moving...")))
        # potentiometers, big and on top so they are easy to read while testing
        W.text(sc, "POTS", (rect.x + 12, rect.y + 28), W.MUTED, 13, True)
        W.text(sc, f"shoulder {fmt(s.sh_raw, '{}')}", (rect.x + 58, rect.y + 25), W.MEASURED, 18, True)
        W.text(sc, f"elbow {fmt(s.el_raw, '{}')}", (rect.x + 214, rect.y + 25), W.MEASURED, 18, True)
        yy = rect.y + 52
        for k, v in rows:
            W.text(sc, k, (rect.x + 12, yy), W.MUTED, 12)
            W.text(sc, v, (rect.x + 168, yy), W.TEXT, 13)
            yy += 17
        if self.pose_errs:
            W.text(sc, "POSE NOT VALID: " + self.pose_errs[0][:26], (rect.x + 12, yy + 2), W.BAD, 12, True)
            yy += 16
        faults = s.faults if s.faults else ["none"]
        W.text(sc, "faults: " + ", ".join(faults)[:52], (rect.x + 12, yy + 2), W.BAD if s.faults else W.OK, 12)

    def draw_ik(self, sc):
        rect = pygame.Rect(916, 58, 354, 472)
        W.panel(sc, rect, "B: TARGET POSITION  (IK, optional module)")
        if self.tab != TAB_IK:
            lines = ["Tab A: just drive the arm in the current mode.", "",
                     "Press 'B: Target (IK)' to enter an X, Y, Z target,",
                     "preview the arm and the PATH, and (in KEYBOARD",
                     "mode) move to it.", "",
                     "Driving never depends on the IK module."]
            if self.ik is None:
                lines += ["", "IK status: " + (self.ik_error or "")]
            for i, l in enumerate(lines):
                W.text(sc, l, (rect.x + 14, rect.y + 34 + i * 18), W.MUTED, 13)
            return
        W.text(sc, "target of the gripper tip, mm (origin: table, base axis)", (rect.x + 14, rect.y + 28), W.MUTED, 12)
        for w in (self.in_x, self.in_y, self.in_z, self.btn_use_cur, self.btn_elbow, self.btn_solve,
                  self.btn_exec, self.btn_stop_auto, self.in_tx, self.in_ty, self.btn_go_xy,
                  self.in_ang, self.in_rad, self.btn_go_ray):
            w.draw(sc)
        pygame.draw.line(sc, W.PANEL_EDGE, (rect.x + 10, rect.y + 160), (rect.right - 10, rect.y + 160), 1)
        W.text(sc, "TEMPLATE  (cm, origin = centre of the rays, Z from above)",
               (rect.x + 14, rect.y + 166), W.MUTED, 11)
        y = rect.y + 252
        if self.ik is None:
            W.text(sc, self.ik_error or "IK unavailable", (rect.x + 14, y), W.BAD, 13)
            return
        res = self.ik_result
        if res is not None:
            col = W.OK if res.ok else W.BAD
            W.text(sc, "REACHABLE + within limits" if res.ok else "NOT POSSIBLE", (rect.x + 14, y), col, 14, True)
            y += 22
            if res.solution:
                s = res.solution
                W.text(sc, f"base {s.base_servo_deg:.1f}  shoulder {s.shoulder_deg:.1f}  elbow {s.elbow_deg:.1f} deg",
                       (rect.x + 20, y), W.TEXT, 13)
                y += 17
                fk = f"   FK error {res.fk_error_mm:.3f} mm" if res.fk_error_mm is not None else ""
                W.text(sc, f"elbow {'up' if s.elbow_up else 'down'}{fk}", (rect.x + 20, y), W.MUTED, 12)
                y += 17
            tx, ty, _ = res.target
            px, py = T.desde_robot(self.cfg, tx, ty)
            pa, pr = T.xy_a_polar(px, py)
            W.text(sc, f"on template: x {px:.1f}  y {py:.1f} cm  |  ray {pa:.0f}  r {pr:.1f} cm",
                   (rect.x + 20, y), W.PREVIEW, 12)
            y += 18
            for e in res.errors[:3]:
                for part in wrap("x " + e, 54)[:2]:
                    W.text(sc, part, (rect.x + 14, y), W.BAD, 12)
                    y += 15
            for wmsg in res.warnings[:2]:
                for part in wrap("! " + wmsg, 54)[:2]:
                    W.text(sc, part, (rect.x + 14, y), W.WARN, 12)
                    y += 15
        ok, why = self.can_execute()
        if not ok and res is not None and res.ok:
            for i, part in enumerate(wrap("Move disabled: " + why, 54)[:2]):
                W.text(sc, part, (rect.x + 14, rect.bottom - 112 + i * 15), W.WARN, 12)
        if self.robot and self.robot.state.connected:
            W.text(sc, "Accuracy depends on pot calibration (+-1-2 deg typ.)", (rect.x + 14, rect.bottom - 48), W.MUTED, 11)
        if res is not None and res.ok and not self.auto_active:
            W.text(sc, "orange line in the drawing = path the arm will follow", (rect.x + 14, rect.bottom - 64),
                   PATH_COLOR, 11)
        if self.auto_active:
            st = self.robot.state
            done = self.auto_reached()
            msg = "target reached (pots within tolerance)" \
                if done else "AUTO: moving towards target..."
            W.text(sc, msg, (rect.x + 14, rect.bottom - 80), W.OK if done else W.COMMANDED, 13, True)

    def draw_rec(self, sc):
        rect = pygame.Rect(916, 58, 354, 472)
        W.panel(sc, rect, "C: RECORD AND PLAY BACK MOVEMENTS")
        for w in self.rec_widgets():
            w.draw(sc)
        W.text(sc, "go to", (rect.x + 14, rect.y + 212), W.MUTED, 12)
        y = rect.y + 244
        pygame.draw.line(sc, W.PANEL_EDGE, (rect.x + 10, y - 4), (rect.right - 10, y - 4), 1)
        W.text(sc, f"POINTS ({len(self.puntos)})", (rect.x + 14, y), W.MUTED, 12, True)
        y += 18
        n_vis = 9
        cur = self.play["i"] if self.play else None
        first = 0 if cur is None else max(0, min(cur - n_vis // 2, len(self.puntos) - n_vis))
        if cur is None and len(self.puntos) > n_vis:
            first = len(self.puntos) - n_vis          # grabando: se ven los ultimos
        if not self.puntos:
            for i, l in enumerate(["1. Connect to the Arduino.",
                                   "2. Move the arm to a position.",
                                   "3. Press 'Save point' (or the P key).",
                                   "4. Repeat for each position (the gripper",
                                   "    is saved too: open/close it first).",
                                   "5. Press 'Play...': the path is drawn,",
                                   "    then 'Confirm move' (KEYBOARD mode).",
                                   "    Any key or E-STOP (Space) stops it."]):
                W.text(sc, l, (rect.x + 14, y + i * 17), W.TEXT, 12)
        for k in range(first, min(len(self.puntos), first + n_vis)):
            p = self.puntos[k]
            col = W.OK if k == cur else W.TEXT
            if k == cur:
                pygame.draw.rect(sc, (40, 70, 52), (rect.x + 8, y - 1, rect.w - 16, 16), border_radius=4)
            W.text(sc, f"{k + 1:2d}  {p.texto()}", (rect.x + 14, y), col, 12)
            y += 17
        # estado
        yb = rect.bottom - 44
        if self.play is not None:
            fase = {"ir": "moving to the point", "pinza": "moving the gripper", "pausa": "pause"}[self.play["fase"]]
            if self.auto_pending is not None:
                fase = "entering AUTO..."
            vuelta = f"  (round {self.play['vuelta']})" if self.play_loop else ""
            W.text(sc, f"PLAYING point {self.play['i'] + 1}/{len(self.puntos)}{vuelta}",
                   (rect.x + 14, yb), W.OK, 13, True)
            W.text(sc, fase + "  - hand on the E-STOP",
                   (rect.x + 14, yb + 20), W.COMMANDED, 12)
        else:
            ok, why = self.can_play()
            if not ok:
                W.text(sc, "Play: " + why, (rect.x + 14, yb + 20), W.WARN, 12)
            else:
                W.text(sc, "ready to play", (rect.x + 14, yb + 20), W.OK, 12)

    def draw_log(self, sc):
        rect = pygame.Rect(916, 536, 354, 174)
        W.panel(sc, rect, "MESSAGES")
        lines = list(self.robot.log)[-8:] if self.robot else ([self.banner] if self.banner else [])
        y = rect.y + 24
        rows = []
        for l in lines:
            col = W.BAD if ("BOARD" in l or "lost" in l or "refused" in l or "STOP" in l) else W.TEXT
            rows += [(part, col) for part in wrap(l, 58)]
        for part, col in rows[-7:]:
            W.text(sc, part, (rect.x + 10, y), col, 11)
            y += 16
        if self.robot and self.robot.raw_lines:
            W.text(sc, "raw: " + self.robot.raw_lines[-1][:54], (rect.x + 10, rect.bottom - 18), W.MUTED, 10)

    def draw_confirm(self, sc):
        # shade everything EXCEPT the drawings, so the planned path stays visible
        shade = pygame.Surface(SIZE, pygame.SRCALPHA)
        shade.fill((0, 0, 0, 160))
        for keep in (pygame.Rect(348, 58, 560, 400), pygame.Rect(348, 464, 230, 246)):
            shade.fill((0, 0, 0, 0), keep)
        sc.blit(shade, (0, 0))
        box = pygame.Rect(916, 58, 354, 472)
        W.panel(sc, box, "CONFIRM MOVEMENT")
        y = box.y + 28
        if self.confirm_kind == "play":
            W.text(sc, f"Play {len(self.puntos)} points" + (" in a loop" if self.play_loop else ""),
                   (box.x + 14, y), W.TEXT, 14, True)
            W.text(sc, "ORANGE line = path the arm will follow", (box.x + 14, y + 22), PATH_COLOR, 13)
            route = self.planned_route()
            probs = route["problems"] if route else []
            y += 50
        else:
            if self.confirm_kind == "goto":
                W.text(sc, f"Go to point {getattr(self, 'goto_index', 0) + 1}", (box.x + 14, y), W.TEXT, 14, True)
            else:
                x, yy, z = self.ik_target
                W.text(sc, f"Go to X {x:.0f}  Y {yy:.0f}  Z {z:.0f} mm", (box.x + 14, y), W.TEXT, 14, True)
            W.text(sc, "Choose the WAY (click or keys 1-5). Thick line = chosen", (box.x + 14, y + 22),
                   W.MUTED, 11)
            for b in self.btn_opts:
                b.draw(sc)
            y = box.y + 92 + 30 * len(self.btn_opts) + 6
            r = self.route_opts[self.route_sel]
            g = r.waypoints[-1]
            W.text(sc, f"end: base {g[0]:.0f}  shoulder {g[1]:.0f}  elbow {g[2]:.0f} deg   ({len(r.waypoints)} steps)",
                   (box.x + 14, y), W.TEXT, 12)
            y += 18
            probs = r.problems
        W.text(sc, "(approximate: each joint at its own speed)", (box.x + 14, y), W.MUTED, 11)
        y += 18
        for pr in probs[:2]:
            for part in wrap("! " + pr, 50)[:2]:
                W.text(sc, part, (box.x + 14, y), W.BAD, 12)
                y += 15
        W.text(sc, "REAL robot: hand on the E-STOP (Space)", (box.x + 14, y + 4),
               W.WARN, 13)
        W.text(sc, "Any key or on-screen stick cancels the move.", (box.x + 14, y + 24), W.TEXT, 12)
        self.btn_confirm.draw(sc)
        self.btn_cancel.draw(sc)


def main(argv=None):
    ap = argparse.ArgumentParser(description="BRAZO CNC control dashboard")
    ap.add_argument("--config", help="JSON file with overrides (default pc/arm_config.json)")
    ap.add_argument("--no-ik", action="store_true", help="disable the optional IK module")
    args = ap.parse_args(argv)
    cfg = C.load(args.config)
    if args.no_ik:
        cfg.ik_enabled = False
    App(cfg).run()


if __name__ == "__main__":
    main()
