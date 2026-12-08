"""Full-teleop mode and controller switching (plan test 6), driven by the scripted pad's "full" scenario.

Checks:
  1. right stick up for 1 s moves the right hand about PAD_SPEED * 1 s along world x, nothing else;
  2. R2 + right stick up for 1 s turns the right hand in place about WORLD -z by about TURN_SPEED * 1 s;
  3. the coincide and insert buttons change nothing in full teleop (mode, state and hand targets unchanged);
  4. Options switches to shared and back; across each switch neither hand jumps (< 2 mm) and no torque saturates;
  5. L2 + left stick left for 1 s turns the left hand in place about world -x;
  6. the hand that is not commanded stays put.
Run from code/:  pixi run python checks/full_teleop_check.py [--tilts L R]
"""
import argparse
import pathlib
import sys

import numpy as np
import pybullet as p

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import build_scene, DT
from scripts.session import Session, FULL, SHARED, START
from scripts.scripted_pad import ScriptedPad
from scripts.relative import log_so3
from scripts.robot import TAU_MAX
from scripts.teleop import PAD_SPEED, TURN_SPEED

ap = argparse.ArgumentParser()
ap.add_argument("--tilts", nargs=2, type=float, default=[45.0, -45.0])
args = ap.parse_args()

robots, tools = build_scene(False, tilts=tuple(args.tilts))
ses = Session(robots, tools, DT, mode=FULL)
ses.settle(1.0)
pad = ScriptedPad("full", ses)
log = []
for _ in range(int(7.0 / DT)):
    ses.step(*pad.read())
    p.stepSimulation()
    s = ses.states()
    log.append((ses.t, s["left"]["x"].copy(), s["left"]["R"].copy(), s["right"]["x"].copy(), s["right"]["R"].copy(),
                ses.mode, ses.state, float(np.max(np.abs(ses.last_tau) / np.concatenate([TAU_MAX, TAU_MAX]))),
                np.concatenate([ses.targets[n][0] for n in ("left", "right")] + [ses.targets[n][1].ravel() for n in ("left", "right")])))


def at(t):
    return log[min(int(round(t / DT)) - 1, len(log) - 1)]


results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {detail}")


a, b = at(0.3), at(1.6)
d = b[3] - a[3]
check("1 right hand forward", abs(d[0] - PAD_SPEED * 1.0) < 0.01 and np.linalg.norm(d[1:]) < 0.005,
      f"moved {np.round(d * 1000, 1)} mm (expected {PAD_SPEED * 1000:.0f} along x)")
a, b = at(1.6), at(2.8)
rot = log_so3(b[4] @ a[4].T)                                       # rotation in world axes
check("2 R2: right hand turns about world -z", abs(np.linalg.norm(rot) - TURN_SPEED) < 0.05 and -rot[2] / np.linalg.norm(rot) > 0.98,
      f"turned {np.degrees(np.linalg.norm(rot)):.1f} deg about world axis {np.round(rot / np.linalg.norm(rot), 3)}, "
      f"position moved {np.linalg.norm(b[3] - a[3]) * 1000:.1f} mm")
a, b = at(2.75), at(3.25)
check("3 coincide/insert ignored in full", b[5] == FULL and b[6] == START and ses.ignored_presses == 2 and np.abs(b[8] - a[8]).max() < 1e-9,
      f"mode {b[5]}, presses ignored {ses.ignored_presses}, hand targets changed by {np.abs(b[8] - a[8]).max():.1e}")
for t_sw, want in ((3.3, SHARED), (4.3, FULL)):
    i0 = int(round(t_sw / DT)) - 2
    ref = log[i0]
    win = log[i0: i0 + int(0.5 / DT)]
    jump = max(max(np.linalg.norm(w[1] - ref[1]), np.linalg.norm(w[3] - ref[3])) for w in win)
    sat = max(w[7] for w in win)
    check(f"4 switch to {want} at {t_sw} s", win[-1][5] == want and jump < 2e-3 and sat < 0.99,
          f"mode {win[-1][5]}{' (' + win[-1][6] + ')' if win[-1][5] == SHARED else ''}, largest hand motion in 0.5 s {jump * 1000:.2f} mm, peak torque {sat:.2f} of limit")
a, b = at(5.4), at(6.6)
rot = log_so3(b[2] @ a[2].T)
check("5 L2: left hand turns about world -x", abs(np.linalg.norm(rot) - TURN_SPEED) < 0.05 and -rot[0] / np.linalg.norm(rot) > 0.98,
      f"turned {np.degrees(np.linalg.norm(rot)):.1f} deg about world axis {np.round(rot / np.linalg.norm(rot), 3)}")
a, b = at(0.3), at(5.3)
check("6 left hand still while only the right is driven", np.linalg.norm(b[1] - a[1]) < 2e-3 and np.linalg.norm(log_so3(a[2].T @ b[2])) < np.radians(0.5),
      f"left hand moved {np.linalg.norm(b[1] - a[1]) * 1000:.2f} mm, turned {np.degrees(np.linalg.norm(log_so3(a[2].T @ b[2]))):.2f} deg")
print(f"{sum(results)}/{len(results)} checks pass")
