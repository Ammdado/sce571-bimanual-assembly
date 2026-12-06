"""Hold and coincide-button test of the shared controller over the start tilt pairs (explainer 7.2, plan tests 2-3).

For each pair of start tilts (left, right) about the camera axis:
  1. settle 1 s (per-arm impedance), then 2 s in START under Lee's controller: how well is the relative pose held?
  2. press the coincide button: after the button move (+0.5 s), are the planes coincident (C1, C2), the hands
     0.3 m apart, the pair at (0.35, 0, 1.15)? Peak torque (share of the limit), peak grasp-constraint force, and
     the smallest gap during the move between the two arms and between each arm and the other hand's part
     (capped at 5 cm: "5.0" means nothing came closer).
Run from code/:
    pixi run python checks/shared_control_check.py                  # all 25 pairs
    pixi run python checks/shared_control_check.py --pairs="0,0;90,-90" --theta=15,-15
"""
import argparse
import pathlib
import sys

import numpy as np
import pybullet as p

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import build_scene, DT, TILTS
from scripts.session import Session, ALIGN
from scripts.relative import relative_pose, midpoint, log_so3
from scripts.reference import D_B, PAIR_CENTRE
from scripts.robot import force_magnitude, TAU_MAX
from scripts import teleop

ap = argparse.ArgumentParser()
ap.add_argument("--pairs", default=None, help="tilt pairs 'left,right;left,right' in degrees (default: all 25)")
ap.add_argument("--theta", default="0,0", help="grasp angles 'socket,peg' in degrees")
ap.add_argument("--hold", type=float, default=2.0)
args = ap.parse_args()
pairs = [tuple(int(v) for v in s.split(",")) for s in args.pairs.split(";")] if args.pairs else [(a, b) for a in TILTS for b in TILTS]
theta = tuple(float(v) for v in args.theta.split(","))

NO_AXES = [0.0, 0.0, 0.0, 0.0, -1.0, -1.0]
idle = [False] * 16
press = list(idle)
press[teleop.BTN_COINCIDE] = True

print(f"grasp angles {theta}; hold {args.hold} s; d_b = {D_B} m, centre {PAIR_CENTRE}")
print(" tilts   | hold: max rel. err | after button: C1 (deg) C2 (mm) dist (mm) centre (mm) | move T | peak |tau|/limit, grasp F | min gap | result")
fails = 0
for a, b in pairs:
    robots, tools = build_scene(False, tilts=(a, b), grasp_angles=theta)
    ses = Session(robots, tools, DT, verbose=False)
    ses.settle(1.0)
    ref = ses.ref
    hold_p = hold_r = 0.0
    peak_tau = peak_F = 0.0
    min_gap = 0.05
    peg, socket = (p.getConstraintInfo(tools[k])[2] for k in ("right", "left"))
    bodies = [(robots["left"], robots["right"]), (robots["left"], peg), (robots["right"], socket)]

    def run(axes, buttons, gaps=False):
        global peak_tau, peak_F, min_gap
        ses.step(axes, buttons)
        p.stepSimulation()
        if gaps:     # closest distance between the arms, and between each arm and the other hand's part
            min_gap = min([min_gap] + [c[8] for a_, b_ in bodies for c in p.getClosestPoints(a_, b_, 0.05)])
        peak_tau = max(peak_tau, float(np.max(np.abs(ses.last_tau) / np.concatenate([TAU_MAX, TAU_MAX]))))
        peak_F = max(peak_F, max(force_magnitude(c) for c in tools.values()))

    for _ in range(int(args.hold / DT)):
        run(NO_AXES, idle)
        s = ses.states()
        pR, RR = relative_pose(s["left"], s["right"])
        hold_p = max(hold_p, np.linalg.norm(pR - ref["p"]))
        hold_r = max(hold_r, np.linalg.norm(log_so3(ref["R"].T @ RR)))
    run(NO_AXES, press)
    T = ses.move.T
    k = 0
    while ses.state != ALIGN and k < int(20 / DT):
        run(NO_AXES, idle, gaps=(k % 20 == 0))
        k += 1
    for _ in range(int(0.5 / DT)):
        run(NO_AXES, idle)
    s = ses.states()
    sA, sB = s["left"], s["right"]
    cA, cB = sA["R"][:, 1], sB["R"][:, 1]
    c1 = np.degrees(np.arccos(min(1.0, abs(cA @ cB))))
    c2 = abs(cA @ (sB["x"] - sA["x"])) * 1000
    dist = np.linalg.norm(sB["x"] - sA["x"])
    cen = np.linalg.norm(midpoint(sA, sB) - PAIR_CENTRE) * 1000
    facing = sA["R"][:, 2] @ sB["R"][:, 2] < -0.9
    ok = (hold_p < 1e-3 and hold_r < np.radians(0.5) and c1 < 1 and c2 < 2 and abs(dist - D_B) < 2e-3 and cen < 5
          and ses.state == ALIGN and peak_tau < 0.99 and min_gap > 0.005)
    fails += not ok
    print(f"{a:+4d},{b:+4d} | {hold_p*1000:5.2f} mm {np.degrees(hold_r):5.2f} deg | {c1:6.2f} {c2:7.2f} {abs(dist-D_B)*1000:8.2f} {cen:9.2f}"
          f"   {'facing' if facing else 'NOT facing'} | {T:5.2f} s | {peak_tau:4.2f}, {peak_F:5.1f} N | {min_gap*100:5.1f} cm | {'ok' if ok else 'FAIL'}")
    p.disconnect()
print(f"{len(pairs) - fails}/{len(pairs)} pairs pass (TDE rho where Mbar was last set: {ses.tde.rho:.2f})")
