"""One teleoperated peg-in-socket trial with two controllers, switched live with the Options ("start") button.

  shared  Lee's relative impedance controller (TDE + IVF) with shared control: coincide button -> the robot makes
          the finger pad planes coincide, 0.3 m apart, pair centred at (0.35, 0, 1.15); then you line the peg up
          in that plane and insert it (notes/2026-12-03-shared-control-explainer.md).
  full    per-arm Cartesian impedance; you drive all 12 DOF. The coincide and insert buttons do nothing.

Controls (DS4; button numbers from pygame's PS4 layout, check yours with `pixi run pad-test`):
  Options               switch shared <-> full (bumpless: the new controller starts from where the hands are)
  shared  Square        coincide (START or ALIGN -> PLANES)
          Circle        insert on / off (freezes the insertion axis; motion across it is damped)
          left stick    move the peg hand in the plane, relative to the socket hand: up/down along the socket hand's
                        x, left/right along its pointing axis (towards / away from the socket)
          right stick   up/down: turn the peg relative to the socket about the plane's normal (both hands turn,
                        half each); up moves the peg's tip up in the top view
  full    left stick + D-pad up/down       left hand (socket): x, y, z
          right stick + Triangle/Cross     right hand (peg): x, y, z
          hold L2 / R2                     the same inputs turn the left / right hand in place: stick up/down about world z,
                                           left/right about world x, the buttons about world y
  The pad rumbles with the peg-socket contact force.

With --gui a second window shows a camera beside the peg hand that always points at the socket hand, and below it a
top view from the middle plane between the hands (scripts/hand_cameras.py); --no-cams turns it off, --axis-lines draws
a line through each tool in the top view. The windows run in their own process (scripts/display.py), so drawing doesn't slow the robot. Closing that window does not end the trial.
On Windows the two windows are placed to fill the screen: the 3D view on the left, the cameras in a full-height
column on the right (scripts/window_layout.py; without the cameras the 3D view fills the screen).

Each hand starts tilted about the camera axis (world x) by -45, 0 or 45 deg, never both 0 (--tilts, random by default);
--grasp-angle holds the socket / peg crooked in the fingers (random: socket -15..15, peg -30..30 deg, 15 deg steps).
--hard draws from the original ranges (tilts to 90, socket to 30, peg to 60 deg). The trial ends on success (peg 30 mm into
the socket), a lost grasp, the time limit, Ctrl+C or closing the window; one row goes to --log.

    python run_teleop.py --gui --pad                          # the experiment: random tilts, start in shared
    python run_teleop.py --gui --pad --mode full --tilts 0 0  # baseline, no tilt
    python run_teleop.py --gui --pad --grasp-angle random     # also a random tool angle in each hand
    python run_teleop.py --gui --pad --participant 1 --mode full --practice   # user study, practice run
    python run_teleop.py --gui --pad --participant 1 --mode full              # user study, recorded run
    python run_teleop.py --script shared --tilts 45 -45 --seconds 40 --log ""   # headless scripted operator

User study (--participant N): the mode is locked, the start case (random tilts and tool angles) follows the run number,
so both modes and all participants get the same cases, and the run goes to data/user-study/user_study.xlsx instead of --log (scripts/study.py).

Run it from this folder in the course environment (conda activate franka-haptics), or with `pixi run`.
"""
import argparse
import time

import numpy as np
import pybullet as p

from scripts.display import Display
from scripts.metrics import TrialMetrics, append_csv, TARGET_DEPTH
from scripts.robot import force_magnitude
from scripts.scene import (build_scene, DT, TILTS, GRASP_ANGLES, PEG_GRASP_ANGLES, EASY_TILTS, EASY_GRASP_ANGLES,
                           EASY_PEG_GRASP_ANGLES)
from scripts.scripted_pad import ScriptedPad
from scripts.session import Session, SHARED, FULL
from scripts import study

SETTLE = 1.0              # settling time before the trial starts (simulated s)
GRASP_BREAK = 12.0        # a grasp is released above this constraint force (N), as in run_trial.py ...
GRASP_HOLD = 0.020        # ... held this long (s) under the default "sustained" rule. The first step of any contact
                          # gives a 1-3 ms spike of 13-16 N in the grasp constraints (Bullet's penetration recovery,
                          # the same at 1 and 3 cm/s) while the part moves < 0.1 mm in the hand; the pilot's
                          # "instant" rule (run_trial.py) drops the part on that spike.
RUMBLE_MIN, RUMBLE_SAT = 0.5, 10.0    # rumble starts at this contact force and is full strength at this (N)
RUMBLE_EVERY = 0.1        # s between rumble commands


def pick(values, choices, rng, name, choices_right=None):
    """Two angles from the command line: 'random' (one draw per hand, the right hand from choices_right if given)
    or two numbers."""
    if len(values) == 1 and values[0] == "random":
        return tuple(float(rng.choice(c)) for c in (choices, choices if choices_right is None else choices_right))
    if len(values) == 2:
        return tuple(float(v) for v in values)
    raise SystemExit(f"--{name}: give 'random' or two numbers")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gui", action="store_true", help="open the PyBullet window")
    parser.add_argument("--pad", action="store_true", help="drive with the gamepad")
    parser.add_argument("--no-cams", action="store_true", help="no camera window (it opens with --gui)")
    parser.add_argument("--axis-lines", action="store_true", help="draw a line through the centre of each tool in the top view (off by default)")
    parser.add_argument("--hand-cam", choices=["peg", "socket"], default="peg", help="which hand carries the hand camera")
    parser.add_argument("--speed", type=float, default=1.0, help="with --gui: 1 = real time, 0.5 = half speed")
    parser.add_argument("--script", choices=["hold", "coincide", "shared", "shared-miss", "full"], help="scripted input instead of the pad (tests)")
    parser.add_argument("--mode", choices=[SHARED, FULL], default=SHARED, help="controller at the start")
    parser.add_argument("--tilts", nargs="+", default=["random"], help="start tilts (deg) of the left, right hand about world x, or 'random'")
    parser.add_argument("--grasp-angle", nargs="+", default=None, help="tool angles (deg) of the socket, peg in the fingers, or 'random' "
                                                                                 "(socket -15..15, peg -30..30, 15 deg steps). Default: 0 0, or random with --participant")
    parser.add_argument("--hard", action="store_true", help="draw random start cases from the full ranges: tilts to 90 deg, socket to 30, peg to 60 (default: 45, 15, 30)")
    parser.add_argument("--seed", type=int, default=None, help="seed for the random draws (default: a new one, logged)")
    parser.add_argument("--seconds", type=float, default=120.0, help="time limit of the trial (simulated s)")
    parser.add_argument("--log", default="trials.csv", help="CSV file the trial's measures are appended to ('' = none)")
    parser.add_argument("--grasp-rule", choices=["sustained", "instant"], default="sustained",
                        help=f"release a grasp when its force is over {GRASP_BREAK:.0f} N for {GRASP_HOLD*1000:.0f} ms (sustained) "
                             "or for one step (instant, the pilot's rule)")
    parser.add_argument("--participant", type=int, default=None, help="user study: participant number (1, 2, ...); saves the run to the Excel file")
    parser.add_argument("--practice", action="store_true", help="user study: mark this as a practice run")
    parser.add_argument("--study-dir", default=study.STUDY_DIR, help="user study: folder of the Excel file")
    args = parser.parse_args()
    if args.practice and args.participant is None:
        parser.error("--practice needs --participant")
    if args.grasp_angle is None:
        args.grasp_angle = ["0", "0"] if args.participant is None else ["random"]
    who = None
    if args.participant is not None:
        if args.participant < 1 or not (args.pad or args.script):
            parser.error("--participant needs a number from 1 up, and --pad")
        practice = "yes" if args.practice else "no"
        trial = study.next_trial(args.study_dir, f"P{args.participant:02d}", args.mode, practice)
        who = {"participant": f"P{args.participant:02d}", "condition": args.mode, "trial": trial, "practice": practice}
        if args.seed is None:
            args.seed = study.start_seed(trial, practice)
        print(f"USER STUDY: {who['participant']}, {args.mode}, {'practice' if args.practice else 'recorded'} run {trial}")
    hold_steps = max(1, int(round(GRASP_HOLD / DT))) if args.grasp_rule == "sustained" else 1

    seed = args.seed if args.seed is not None else int(np.random.SeedSequence().entropy % 100000)
    rng = np.random.default_rng(seed)
    tilt_set, socket_set, peg_set = (TILTS, GRASP_ANGLES, PEG_GRASP_ANGLES) if args.hard else (EASY_TILTS, EASY_GRASP_ANGLES, EASY_PEG_GRASP_ANGLES)
    tilts = pick(args.tilts, tilt_set, rng, "tilts")
    while args.tilts == ["random"] and tilts == (0.0, 0.0):    # no tilt at all is trivial: the hands already face each other
        tilts = pick(args.tilts, tilt_set, rng, "tilts")
    thetas = pick(args.grasp_angle, socket_set, rng, "grasp-angle", peg_set)
    print(f"start tilts (left, right): {tilts} deg; grasp angles (socket, peg): {thetas} deg; seed {seed}")

    robots, tools = build_scene(False, tilts=tilts, grasp_angles=thetas)
    ses = Session(robots, tools, DT, mode=args.mode, lock_mode=who is not None)
    print(f"TDE: Mbar = c diag(M(q)) per arm, recomputed when each shared phase starts; now c = {ses.tde.mbar_scale[0]:.3f}, "
          f"{ses.tde.mbar_scale[1]:.3f}, spectral radius of I - M^-1 Mbar = {ses.tde.rho:.2f} (must be < 1)")
    ses.settle(SETTLE)
    metrics = TrialMetrics(tools)
    extra = study.StudyMetrics(robots, ses) if who else None

    pad = None
    if args.script:
        pad = ScriptedPad(args.script, ses)
    elif args.pad:
        import pygame
        from controller_test_ps5 import F710Controller      # unchanged copy of the course file, in this folder
        pygame.init()
        try:
            pad = F710Controller(index=0)
        except ValueError:
            p.disconnect()
            raise SystemExit("No gamepad found. Plug the controller in with a data cable (some cables only charge), "
                             "check that it is listed by `pixi run pad-list` (conda: python controller_test_ps5.py --list), "
                             "then start again. Without --pad the arms just hold still.")
    display = Display(robots, ses.peg, ses.socket, not args.no_cams, args.axis_lines, args.hand_cam) if args.gui else None

    outcome = "ended early"
    wall_start = time.time()
    pace = time.perf_counter()                                 # when the next step is due
    last_rumble = -1.0
    over = {name: 0 for name in tools}                         # consecutive steps above GRASP_BREAK
    peak_grasp = 0.0
    try:
        for _ in range(int(args.seconds / DT)):
            axes, buttons = pad.read() if pad is not None else (None, None)
            force = ses.step(axes, buttons)
            for name, constraint in tools.items():
                if constraint is None:
                    continue
                fg = force_magnitude(constraint)
                peak_grasp = max(peak_grasp, fg)
                over[name] = over[name] + 1 if fg > GRASP_BREAK else 0
                if over[name] >= hold_steps:
                    print(f"{name} grasp slipped: constraint force {fg:.1f} N for {over[name]} ms. Detaching.")
                    p.removeConstraint(constraint)
                    tools[name] = None
            p.stepSimulation()
            if extra is not None:
                extra.step(DT, axes, buttons)
            grasps_ok = all(c is not None for c in tools.values())
            if metrics.step(DT, grasps_ok):
                outcome = "success"
                print(f"Success: peg {TARGET_DEPTH*1000:.0f} mm into the socket at t = {metrics.t:.2f} s ({ses.label()})")
                break
            if not grasps_ok:
                outcome = "grasp lost"
                break
            if pad is not None and force > RUMBLE_MIN and ses.t - last_rumble >= RUMBLE_EVERY:
                pad.vibrate(min(1.0, force / RUMBLE_SAT), int(1000 * RUMBLE_EVERY * 1.2))
                last_rumble = ses.t
            if display is not None:
                if not display.update(f"shared: {ses.state}" if ses.mode == SHARED else "full teleop"):            # the main window was closed
                    outcome = "ended early"
                    break
                pace += DT / args.speed
                ahead = pace - time.perf_counter()
                if ahead > 0.002:                              # sleep only while ahead of the clock
                    time.sleep(ahead)
                elif ahead < -0.05:                            # fell behind: go on from here, don't race to catch up
                    pace = time.perf_counter()
        else:
            outcome = "time limit"
    except KeyboardInterrupt:
        outcome = "stopped"
    except p.error:                                            # the window was closed
        outcome = "ended early"
    finally:
        mode = f"script {args.script}" if args.script else ("gamepad" if args.pad else "no input")
        row = metrics.summary(outcome, mode, time.time() - wall_start,
                              start_mode=args.mode, end_mode=ses.mode, tilt_left=tilts[0], tilt_right=tilts[1],
                              theta_socket=thetas[0], theta_peg=thetas[1], seed=seed, grasp_rule=args.grasp_rule,
                              peak_grasp_force_N=round(peak_grasp, 1), **ses.summary_fields())
        print("trial: " + ", ".join(f"{k} {v}" for k, v in row.items() if k != "date"))
        if who:
            path, written = study.save_run(args.study_dir, {
                **who, "tilt_left_deg": tilts[0], "tilt_right_deg": tilts[1], "angle_socket_deg": thetas[0], "angle_peg_deg": thetas[1],
                "seed": seed, "axis_lines": "yes" if args.axis_lines else "no", "hand_camera": "none" if args.no_cams or not args.gui else args.hand_cam,
                **extra.row(row, [n for n, c in tools.items() if c is None])})
            print(f"saved to {path}" if written else f"run saved, but {path} is open in Excel: close it, the next run updates it")
        elif args.log:
            append_csv(args.log, row)
            print(f"appended to {args.log}")
        if display is not None:
            display.close()
        if pad is not None:
            pad.close()
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    main()
