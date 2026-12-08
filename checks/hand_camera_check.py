"""Camera views: run a scripted shared trial headless and save both camera views at each state change.

    pixi run python checks/hand_camera_check.py --tilts 45 -45 --grasp-angle 15 -30 --out ../figures/hand-cameras

Saves <out>/<tilts>_<grasp angles>_<n>_<state>.png (hand camera on top, top view below) when the trial enters a new state and at the end,
and prints the mean render time. Headless it uses the CPU renderer (TinyRenderer), which is slower than the GUI's
OpenGL renderer and draws without shadows, so the timing here is an upper bound.
"""
import argparse
import os
import sys
import time

import cv2
import pybullet as p

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from scripts.hand_cameras import HandCameras
from scripts.metrics import TrialMetrics
from scripts.scene import build_scene, DT
from scripts.scripted_pad import ScriptedPad
from scripts.session import Session


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tilts", nargs=2, type=float, default=[0, 0])
    ap.add_argument("--grasp-angle", nargs=2, type=float, default=[0, 0])
    ap.add_argument("--script", default="shared")
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--extra", type=float, nargs="*", default=[], help="also save frames at these trial times (s)")
    ap.add_argument("--axis-lines", action="store_true")
    ap.add_argument("--hand-cam", choices=["socket", "peg"], default="peg")
    ap.add_argument("--out", default="hand_camera_frames", help="folder for the PNGs (default: hand_camera_frames)")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    robots, tools = build_scene(False, tilts=args.tilts, grasp_angles=args.grasp_angle)
    ses = Session(robots, tools, DT, verbose=False)
    ses.settle(1.0)
    metrics = TrialMetrics(tools)
    pad = ScriptedPad(args.script, ses)
    cams = HandCameras(robots, ses.peg, ses.socket, show=False, renderer=p.ER_TINY_RENDERER, axis_lines=args.axis_lines, hand=args.hand_cam)
    tag = f"t{args.tilts[0]:+.0f}{args.tilts[1]:+.0f}_g{args.grasp_angle[0]:+.0f}{args.grasp_angle[1]:+.0f}"
    saved, n, last_state, extra = [], 0, None, sorted(args.extra)
    times = []

    def save(name):
        nonlocal n
        t0 = time.perf_counter()
        frame = cams.grab(f"{ses.label()}  t = {ses.t:.1f} s")
        times.append(time.perf_counter() - t0)
        path = os.path.join(args.out, f"{tag}_{n}_{name}.png")
        cv2.imwrite(path, frame)
        saved.append(path)
        n += 1

    outcome = "time limit"
    for _ in range(int(args.seconds / DT)):
        if ses.state != last_state:
            save(ses.state)
            last_state = ses.state
        if extra and ses.t >= extra[0]:
            save(f"t{extra.pop(0):.1f}")
        axes, buttons = pad.read()
        ses.step(axes, buttons)
        p.stepSimulation()
        if metrics.step(DT, all(c is not None for c in tools.values())):
            outcome = "success"
            break
    save("end")
    print(f"{tag}: {outcome} at t = {ses.t:.2f} s; {len(saved)} frames, render {1000 * sum(times) / len(times):.0f} ms "
          f"per pair (TinyRenderer)")
    for s in saved:
        print("  " + os.path.relpath(s))
    p.disconnect()


if __name__ == "__main__":
    main()
