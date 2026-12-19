#!/usr/bin/env python3
"""registrar_pid.py - log REAL step responses of the arm for the PID report (1 Dec 2026).

Writes one CSV per test into ../datos/ (or --out). The MATLAB script
matlab/process_experiments.m turns those CSV files into the figures and tables
tagged EXPERIMENT. The measurements come from the Arduino.

Three experiments
-----------------
1) identificar  (sketch firmware/ensayo_pid.ino)
   Open-loop PWM steps on one joint: gives the dead zone, the speed per PWM and
   the time constant, i.e. the real values for matlab/params_joints.m.
       python registrar_pid.py identificar --port COM3 --joint shoulder

2) ensayo  (sketch firmware/ensayo_pid.ino)
   Closed-loop steps with the SAME step and start pose for every gain set
   (Kp low / high, Kd sweep, Ki, earlier gains, final PD). This is the
   "comparison of controller configurations" the professor asks for.
       python registrar_pid.py ensayo --port COM3 --joint shoulder
       python registrar_pid.py ensayo --port COM3 --joint elbow --plan compare

3) final  (your normal sketch brazo_repo.ino, NOT modified)
   The controller as deployed: this script talks to the board exactly like the
   GUI (heartbeat H, M,1 then M,2, T commands) and records the S telemetry
   (20 Hz): desired vs actual position and PWM of both joints.
       python registrar_pid.py final --port COM3 --joint shoulder

Before running: upload the right sketch, CLOSE the Arduino Serial Monitor and the
GUI (only one program can use the COM port), keep the 12 V switch at hand.
Requires:  pip install pyserial
"""
from __future__ import annotations

import argparse
import datetime as dt
import os
import sys
import time

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing:  pip install pyserial")

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DEFAULT = os.path.normpath(os.path.join(HERE, "..", "datos"))

# ------------------------------------------------------------------ calibration
# Same 2-point calibration as brazo_repo.ino (shGrados / elGrados). Update both if you re-measure.
CAL = {
    "shoulder": dict(raw_a=457, deg_a=45.0, raw_b=642, deg_b=90.0, idx=0),
    "elbow":    dict(raw_a=685, deg_a=0.0,  raw_b=753, deg_b=-45.0, idx=1),
}


def to_deg(joint: str, raw: float) -> float:
    c = CAL[joint]
    return c["deg_a"] + (raw - c["raw_a"]) * (c["deg_b"] - c["deg_a"]) / (c["raw_b"] - c["raw_a"])


def to_counts(joint: str, deg: float) -> int:
    c = CAL[joint]
    return int(round(c["raw_a"] + (deg - c["deg_a"]) * (c["raw_b"] - c["raw_a"]) / (c["deg_b"] - c["deg_a"])))


# ------------------------------------------------------------------ test plans
# Step used for EVERY configuration of a joint (identical conditions).
STEP = {"shoulder": (60.0, 90.0), "elbow": (-30.0, 0.0)}
FINAL = {"shoulder": dict(kp=6.0, ki=0.0, kd=1.5, minpwm=200, maxpwm=255),
         "elbow":    dict(kp=3.0, ki=0.0, kd=0.9, minpwm=180, maxpwm=255)}
EARLIER = {"shoulder": dict(kp=6.0, ki=0.0, kd=1.5, minpwm=150, maxpwm=255),
           "elbow":    dict(kp=2.0, ki=0.0, kd=0.9, minpwm=120, maxpwm=255)}


def plan_for(joint: str, which: str):
    """List of (group, label, gains). Same groups/labels as matlab/controller_configs.m."""
    f = FINAL[joint]
    kp_sweep = [0.5, 2, 6, 15, 40] if joint == "shoulder" else [0.5, 1, 3, 8, 20]
    kd_sweep = [0, f["kd"], 50, 150, 400]
    g = lambda **kw: {**f, **kw}
    compare = [
        ("compare", f"P only, no dead-zone comp. (Kp={f['kp']:g}, minPWM=0)", g(kd=0, minpwm=0)),
        ("compare", "Earlier gains (Kp={kp:g}, Kd={kd:g}, minPWM={minpwm})".format(**EARLIER[joint]), dict(EARLIER[joint])),
        ("compare", "Kp too low (Kp=0.5)", g(kp=0.5, kd=0)),
        ("compare", "Kp too high (Kp=40)", g(kp=40, kd=0)),
        ("compare", f"Final PD (Kp={f['kp']:g}, Kd={f['kd']:g}, minPWM={f['minpwm']})", dict(f)),
    ]
    kp = [("kp", f"Kp = {k:g}", g(kp=k, kd=0)) for k in kp_sweep]
    kd = [("kd", f"Kd = {k:g}", g(kd=k)) for k in kd_sweep]
    ki = [("ki", f"Ki = {k:g} (minPWM = 0)", g(ki=k, minpwm=0)) for k in (0, 10, 40, 150)]
    plans = {"compare": compare, "kp": kp, "kd": kd, "ki": ki, "all": compare + kp + kd + ki}
    return plans[which]


# ------------------------------------------------------------------ helpers
def open_port(port: str) -> serial.Serial:
    s = serial.Serial(port, 115200, timeout=0.05)
    time.sleep(2.0)            # the board resets when the port opens
    s.reset_input_buffer()
    return s


def send(s: serial.Serial, line: str):
    s.write((line + "\n").encode())


def read_lines(s: serial.Serial):
    buf = b""
    while True:
        chunk = s.read(256)
        if not chunk:
            yield None
            continue
        buf += chunk
        while b"\n" in buf:
            ln, buf = buf.split(b"\n", 1)
            yield ln.decode(errors="replace").strip()


def write_csv(path: str, meta: dict, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        f.write("# " + "; ".join(f"{k}={v}" for k, v in meta.items()) + "\n")
        f.write("t_s,ref_counts,pos_counts,u,pwm,ref_deg,pos_deg\n")
        for r in rows:
            f.write(",".join("nan" if x is None else (f"{x:.4f}" if isinstance(x, float) else str(x)) for x in r) + "\n")
    print(f"   saved {path}  ({len(rows)} samples)")


def safe_name(txt: str) -> str:
    keep = "".join(ch if ch.isalnum() else "_" for ch in txt)
    while "__" in keep:
        keep = keep.replace("__", "_")
    return keep.strip("_")[:60]


def ask(msg: str) -> str:
    try:
        return input(msg).strip().lower()
    except EOFError:
        return ""


# ------------------------------------------------------------------ ensayo_pid.ino driver
def run_test(s, joint, cmd, dur_ms, timeout=None):
    """Send a 's' or 'o' command and collect D lines until E."""
    send(s, cmd)
    rows, t_start = [], time.time()
    timeout = timeout or (dur_ms / 1000.0 + 3.0)
    for ln in read_lines(s):
        if time.time() - t_start > timeout:
            send(s, "x")
            print("   ! timeout, motor stopped")
            break
        if ln is None:
            continue
        if ln.startswith("D,"):
            p = ln.split(",")
            try:
                t, ref, pos, u10, pwm = int(p[1]), int(p[2]), int(p[3]), int(p[4]), int(p[5])
            except (ValueError, IndexError):
                continue
            rows.append((t / 1000.0, ref, pos, u10 / 10.0, pwm, to_deg(joint, ref), to_deg(joint, pos)))
        elif ln.startswith("E"):
            break
        elif ln.startswith("!"):
            print("   board:", ln)
    return rows


def set_gains(s, k, tol=0):
    send(s, f"g {k['kp']} {k['ki']} {k['kd']} {k['minpwm']} {k['maxpwm']} {tol}")
    time.sleep(0.1)


def go_to(s, joint, deg, ms=4000):
    """Move to a pose with the final gains + a dead band (not logged)."""
    set_gains(s, FINAL[joint], tol=3)
    run_test(s, joint, f"s {to_counts(joint, deg)} {ms}", ms)


def cmd_ensayo(a):
    s = open_port(a.port)
    send(s, f"j {CAL[a.joint]['idx']}"); time.sleep(0.2)
    start, target = STEP[a.joint]
    tests = plan_for(a.joint, a.plan)
    print(f"{len(tests)} tests on the {a.joint}: step {start} -> {target} deg, {a.dur} ms each, x{a.repeats}")
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M")
    for group, label, k in tests:
        for rep in range(1, a.repeats + 1):
            r = ask(f"\n[{group}] {label}  (rep {rep})  Enter = run, s = skip, q = quit: ")
            if r == "q":
                s.close(); return
            if r == "s":
                continue
            go_to(s, a.joint, start)
            time.sleep(0.5)
            set_gains(s, k, tol=0)
            rows = run_test(s, a.joint, f"s {to_counts(a.joint, target)} {a.dur}", a.dur)
            meta = dict(joint=a.joint, group=group, label=label, source="ensayo_pid.ino 100 Hz", t_step=0.2,
                        start_deg=start, target_deg=target, rep=rep, date=stamp, **k)
            write_csv(os.path.join(a.out, f"{a.joint}_{group}_{safe_name(label)}_r{rep}.csv"), meta, rows)
    go_to(s, a.joint, start)
    s.close()


def cmd_identificar(a):
    s = open_port(a.port)
    send(s, f"j {CAL[a.joint]['idx']}"); time.sleep(0.2)
    mid = sum(STEP[a.joint]) / 2.0
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M")
    levels = [int(x) for x in a.levels.split(",")]
    print(f"Open-loop steps on the {a.joint}: PWM {levels}, {a.dur} ms each, starting at {mid:.0f} deg")
    for pwm in levels:
        for sign in (+1, -1):
            r = ask(f"\nOpen loop PWM {sign * pwm:+d}  Enter = run, s = skip, q = quit: ")
            if r == "q":
                s.close(); return
            if r == "s":
                continue
            go_to(s, a.joint, mid)
            time.sleep(0.5)
            rows = run_test(s, a.joint, f"o {sign * pwm} {a.dur}", a.dur)
            meta = dict(joint=a.joint, group="openloop", label=f"open loop PWM {sign * pwm:+d}", pwm=sign * pwm,
                        source="ensayo_pid.ino 100 Hz", t_step=0.2, date=stamp)
            write_csv(os.path.join(a.out, f"{a.joint}_openloop_{'p' if sign > 0 else 'm'}{pwm}.csv"), meta, rows)
    go_to(s, a.joint, mid)
    s.close()


# ------------------------------------------------------------------ brazo_repo.ino driver (as the GUI)
# S line: S,ms,mode,flags,faults,ax0,ax1,ax2,ax3,base,grip,sh_raw,sh_deg,sh_tgt,sh_pwm,el_raw,el_deg,el_tgt,el_pwm
def cmd_final(a):
    s = open_port(a.port)
    lines = read_lines(s)
    last_h = 0.0
    state = {}

    def pump(seconds, log=None):
        nonlocal last_h
        t_end = time.time() + seconds
        while time.time() < t_end:
            if time.time() - last_h > 0.1:
                send(s, "H"); last_h = time.time()
            ln = next(lines)
            if ln is None:
                continue
            if ln.startswith("S,"):
                p = ln.split(",")
                if len(p) < 19:
                    continue
                try:
                    st = dict(ms=int(p[1]), mode=int(p[2]), flags=int(p[3]), base=float(p[9]), grip=float(p[10]),
                              sh_raw=int(p[11]), sh_deg=float(p[12]), sh_tgt=float(p[13]), sh_pwm=int(p[14]),
                              el_raw=int(p[15]), el_deg=float(p[16]), el_tgt=float(p[17]), el_pwm=int(p[18]))
                except ValueError:
                    continue
                state.update(st)
                if log is not None:
                    log.append(st)
            elif ln.startswith("!") or ln.startswith("I,"):
                print("   board:", ln)

    send(s, "H"); pump(1.0)
    if not state:
        sys.exit("No S lines from the board: is brazo_repo.ino uploaded and the GUI closed?")
    send(s, "M,1"); pump(0.4)
    send(s, "M,2"); pump(0.4)
    other = "elbow" if a.joint == "shoulder" else "shoulder"
    keep_other = state["el_deg"] if a.joint == "shoulder" else state["sh_deg"]
    pts = [float(x) for x in a.points.split(",")] if a.points else (
        [60, 90, 70, 110, 80, 60] if a.joint == "shoulder" else [-30, 0, -20, 20, -10, -30])
    print(f"Final controller (brazo_repo AUTO): {a.joint} -> {pts} deg, {other} held at {keep_other:.1f} deg, {a.hold} s per point")
    if ask("Enter = start, q = quit: ") == "q":
        send(s, "M,0"); s.close(); return
    log = []
    base, grip = state["base"], state["grip"]
    pump(0.5, log)
    t_cmd = []
    for p in pts:
        sh, el = (p, keep_other) if a.joint == "shoulder" else (keep_other, p)
        send(s, f"T,{base:.0f},{sh:.1f},{el:.1f},{grip:.0f}")
        t_cmd.append(state.get("ms", 0))
        pump(a.hold, log)
    send(s, "M,0"); pump(0.3)
    s.close()
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M")
    k = "sh" if a.joint == "shoulder" else "el"
    t0 = log[0]["ms"]
    rows, ref = [], log[0][k + "_deg"]
    for st in log:
        tgt = st[k + "_tgt"]
        if tgt == tgt:             # not nan -> AUTO goal of this joint
            ref = tgt
        rows.append(((st["ms"] - t0) / 1000.0, to_counts(a.joint, ref), st[k + "_raw"], None, st[k + "_pwm"],
                     ref, st[k + "_deg"]))
    gains = FINAL[a.joint]
    meta = dict(joint=a.joint, group="final", label="Final PD, AUTO (brazo_repo.ino)", source="brazo_repo.ino S lines 20 Hz",
                points=" ".join(f"{x:g}" for x in pts), hold_s=a.hold, date=stamp, **gains)
    write_csv(os.path.join(a.out, f"{a.joint}_final_sequence_{stamp}.csv"), meta, rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("ensayo", "identificar", "final"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True, help="e.g. COM3 or /dev/ttyACM0")
        p.add_argument("--joint", choices=("shoulder", "elbow"), required=True)
        p.add_argument("--out", default=OUT_DEFAULT)
    sub.choices["ensayo"].add_argument("--plan", default="all", choices=("all", "compare", "kp", "kd", "ki"))
    sub.choices["ensayo"].add_argument("--dur", type=int, default=4000, help="ms after the step")
    sub.choices["ensayo"].add_argument("--repeats", type=int, default=1)
    sub.choices["identificar"].add_argument("--levels", default="150,175,200,225,255")
    sub.choices["identificar"].add_argument("--dur", type=int, default=600, help="ms per open-loop step (short!)")
    sub.choices["final"].add_argument("--points", default="", help="comma list of angles, deg")
    sub.choices["final"].add_argument("--hold", type=float, default=6.0, help="s per point")
    a = ap.parse_args()
    {"ensayo": cmd_ensayo, "identificar": cmd_identificar, "final": cmd_final}[a.cmd](a)


if __name__ == "__main__":
    main()
