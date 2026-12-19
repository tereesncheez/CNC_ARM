#!/usr/bin/env python3
"""generar_apilado.py - build a cube-stacking (pick & place) sequence for the "C: Record" tab.

Copy next to run_gui.py (folder pc/). It uses the SAME IK, template coordinates and
sequence format as the dashboard, so the result is played with the existing
"Play" button (no firmware or GUI change):
    python generar_apilado.py --pick "0,20;5,20;-5,20" --place "10,15" --cube 25
    -> pc/secuencias/apilar_3.json   (then: dashboard, tab C: Record, load, Play)

Coordinates are the professor's TEMPLATE in cm (x right of the sheet, y away from
the base), like the IK tab. For each cube k (0 = bottom of the tower) the states are
    APPROACH (above pick, open) -> DESCEND -> GRIP (close) -> LIFT ->
    TRANSFER (above tower) -> PLACE (level k) -> RELEASE (open) -> RETREAT
i.e. the IDLE/APPROACH/GRIP/LIFT/PLACE/RETURN state machine of the course, executed
by the dashboard's non-blocking Play state machine (play_tick in app.py).

IMPORTANT: the link lengths in config.py are still placeholders marked MEASURE.
Until they are measured, the computed poses will not land on the cubes.
"""
import argparse
import sys

from brazo import config as C
from brazo import inverse_kinematics as IK
from brazo import plantilla as T
from brazo import secuencia as SEQ

# IK range accepted by brazo_repo.ino (C line): outside it the board clamps the target
SH_RANGE, EL_RANGE, INTER_RANGE = (20, 135), (-60, 45), (20, 160)


def pose(cfg, x_cm, y_cm, z_mm, grip, base_hint=None):
    X, Y = T.a_robot(cfg, x_cm, y_cm)
    r = IK.solve(cfg, X, Y, z_mm, current_base_servo=base_hint)
    if not r.ok:
        sys.exit(f"Point ({x_cm}, {y_cm}) cm, z {z_mm:.0f} mm: {r.summary()}")
    s = r.solution
    il = s.shoulder_deg - s.elbow_deg
    if not (SH_RANGE[0] <= s.shoulder_deg <= SH_RANGE[1] and EL_RANGE[0] <= s.elbow_deg <= EL_RANGE[1]
            and INTER_RANGE[0] <= il <= INTER_RANGE[1]):
        print(f"WARNING ({x_cm}, {y_cm}) z {z_mm:.0f}: shoulder {s.shoulder_deg:.1f} elbow {s.elbow_deg:.1f} "
              f"outside the brazo_repo IK range -> the board will clamp it")
    return SEQ.Punto(round(s.base_servo_deg, 1), round(s.shoulder_deg, 1), round(s.elbow_deg, 1), float(grip))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pick", required=True, help='cube positions "x,y;x,y;..." in template cm')
    ap.add_argument("--place", required=True, help='tower position "x,y" in template cm')
    ap.add_argument("--cube", type=float, default=25.0, help="cube side, mm")
    ap.add_argument("--clear", type=float, default=30.0, help="safe height above the tower, mm")
    ap.add_argument("--grip-open", type=float, default=90.0, help="servo angle open (brazo_repo: 90)")
    ap.add_argument("--grip-closed", type=float, default=0.0, help="servo angle closed (brazo_repo: 0)")
    ap.add_argument("--pause", type=float, default=0.5, help="pause at each point, s")
    ap.add_argument("--name", default="")
    ap.add_argument("--config", default=None)
    a = ap.parse_args()
    cfg = C.load(a.config)
    picks = [tuple(float(v) for v in p.split(",")) for p in a.pick.split(";") if p.strip()]
    px, py = (float(v) for v in a.place.split(","))
    n, s = len(picks), a.cube
    z_safe = n * s + a.clear
    op, cl = a.grip_open, a.grip_closed
    pts = []
    for k, (x, y) in enumerate(picks):
        z_grasp = s / 2.0                     # fingers at mid-height of a cube on the table
        z_place = k * s + s / 2.0 + 2.0       # level k of the tower, 2 mm above contact
        pts += [pose(cfg, x, y, z_safe, op),     # APPROACH
                pose(cfg, x, y, z_grasp, op),    # DESCEND
                pose(cfg, x, y, z_grasp, cl),    # GRIP (same pose, gripper closes, Play waits)
                pose(cfg, x, y, z_safe, cl),     # LIFT
                pose(cfg, px, py, z_safe, cl),   # TRANSFER
                pose(cfg, px, py, z_place, cl),  # PLACE
                pose(cfg, px, py, z_place, op),  # RELEASE
                pose(cfg, px, py, z_safe, op)]   # RETREAT
    name = a.name or f"apilar_{n}"
    path = SEQ.guardar(name, pts, a.pause)
    print(f"{len(pts)} points ({n} cubes) saved to {path}")
    for i, p in enumerate(pts):
        print(f"  {i + 1:2d}  {p.texto()}")


if __name__ == "__main__":
    main()
