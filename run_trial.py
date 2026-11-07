"""One trial: the left Franka holds the socket, the right Franka holds the peg, both under Cartesian impedance control.

Each hand holds its start pose; with --pad the gamepad moves both hands' targets (see scripts/teleop.py).
A grasp is released if its constraint force goes over a threshold.

The trial ends on success (peg at the target depth, scripts/metrics.py), when a grasp is lost, at the
time limit (--seconds), or with Ctrl+C ("stopped"); closing the window logs "ended early". Its measures are printed and appended as one row to --log.
To reset, start the script again: it rebuilds the same scene and start poses every time.

    python run_trial.py --gui            # watch it
    python run_trial.py --gui --pad      # move both hands with the gamepad
    python run_trial.py --seconds 5      # headless; prints how well each arm held

Run it from this folder in the course environment (conda activate franka-haptics), or with `pixi run`.
The controller is per-arm Cartesian impedance with gravity compensation (scripts/controllers.py).
"""
from scripts.controllers import impedance_torque
from scripts.robot import read_state, force_magnitude, tool_gravity, ARM
from scripts.scene import build_scene, DT
from scripts.teleop import update_target
from scripts.metrics import TrialMetrics, append_csv, TARGET_DEPTH

import argparse
import time

import numpy as np
import pybullet as p

SETTLE = 1.0        # settling time before each trial starts (simulated s)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gui", action="store_true", help="open the PyBullet window")
    parser.add_argument("--pad", action="store_true", help="move both hands' targets with the gamepad")
    parser.add_argument("--seconds", type=float, default=60.0, help="time limit of the trial (simulated s)")
    parser.add_argument("--log", default="pilot_results.csv", help="CSV file the trial's measures are appended to ('' = none)")
    parser.add_argument("--offset", type=float, default=0.0,
                        help="random start offset of the socket across the insertion axis, up to +-this many mm in x and z")
    parser.add_argument("--seed", type=int, default=None, help="seed for --offset (default: a new random one, logged)")
    args = parser.parse_args()

    robots, tools = build_scene(args.gui)
    targets = {}
    for name, robot in robots.items():
        s = read_state(robot)
        targets[name] = [s["x"].copy(), s["R"].copy()]       # hold the start pose

    # Without an offset the peg starts lined up with the hole to about 1 mm, inside the clearance, so the
    # task would only need a straight push. The offset moves the socket hand across the insertion axis
    # (world y), and the operator has to line the peg up first.
    seed = args.seed if args.seed is not None else int(np.random.SeedSequence().entropy % 100000)
    offset = np.zeros(3)
    if args.offset > 0:
        dx, dz = np.random.default_rng(seed).uniform(-args.offset, args.offset, 2) / 1000.0
        offset = np.array([dx, 0.0, dz])
        targets["left"][0] = targets["left"][0] + offset
        print(f"socket start offset: x {dx*1000:+.1f} mm, z {dz*1000:+.1f} mm (seed {seed})")

    # Let both arms settle (and the socket reach its offset) before the trial clock and the measures start.
    for _ in range(int(SETTLE / DT)):
        states = {name: read_state(robot) for name, robot in robots.items()}
        for name, robot in robots.items():
            tau = impedance_torque(states[name], *targets[name], g_tool=tool_gravity(states[name], tools.get(name)))
            p.setJointMotorControlArray(robot, ARM, p.TORQUE_CONTROL, forces=tau.tolist())
        p.stepSimulation()
    start = {name: read_state(robot)["x"] for name, robot in robots.items()}
    metrics = TrialMetrics(tools)
    outcome = "ended early"          # changed below; stays if the window is closed or an error stops the loop
    wall_start = time.time()

    pad = None
    if args.pad:
        import pygame
        from controller_test_ps5 import F710Controller      # unchanged copy of the course file, in this folder
        pygame.init()
        pad = F710Controller(index=0)

    max_speed = 0.0
    try:
        for _ in range(int(args.seconds / DT)):
            states = {name: read_state(robot) for name, robot in robots.items()}
            if pad is not None:
                axes, buttons = pad.read()
                inputs = [axes, buttons]
                targets["right"][0] = update_target(targets["right"][0], states["right"], "right",inputs)
                targets["left"][0] = update_target(targets["left"][0], states["left"], "left",inputs)
            for name, robot in robots.items():
                g_tool = tool_gravity(states[name], tools.get(name))   # weight of the held peg or socket
                tau = impedance_torque(states[name], *targets[name], g_tool=g_tool)
                p.setJointMotorControlArray(robot, ARM, p.TORQUE_CONTROL, forces=tau.tolist())
                max_speed = max(max_speed, float(np.abs(states[name]["dq"]).max()))
            if tools is not None:
                for name, constraint in tools.items():
                    breaking_threshold = 12.0
                    force = force_magnitude(tools[name])
                    if force > breaking_threshold:
                        print(f"Peg slipped! Force exceeded threshold: {force:.2f}N. Detaching.")
                        p.removeConstraint(constraint)
                        tools[name] = None  # Clear the constraint so it stops tracking

            p.stepSimulation()
            grasps_ok = all(c is not None for c in tools.values())
            if metrics.step(DT, grasps_ok):
                outcome = "success"
                print(f"Success: peg {TARGET_DEPTH*1000:.0f} mm into the socket at t = {metrics.t:.2f} s")
                break
            if not grasps_ok:
                outcome = "grasp lost"
                break
            if args.gui:
                time.sleep(DT)                                # roughly real time
        else:                                                 # the loop ran out without a break
            outcome = "time limit"
    except KeyboardInterrupt:
        outcome = "stopped"
    finally:
        row = metrics.summary(outcome, "gamepad" if pad is not None else "no input", time.time() - wall_start,
                              offset_x_mm=round(offset[0] * 1000, 1), offset_z_mm=round(offset[2] * 1000, 1),
                              seed=seed if args.offset > 0 else "")
        print("trial: " + ", ".join(f"{k} {v}" for k, v in row.items() if k != "date"))
        if args.log:
            append_csv(args.log, row)
            print(f"appended to {args.log}")
        for name, robot in robots.items():
            s = read_state(robot)
            drift = np.linalg.norm(s["x"] - start[name]) * 1000
            tilt = np.degrees(np.arccos(np.clip((np.trace(targets[name][1].T @ s["R"]) - 1) / 2, -1, 1)))
            print(f"{name}: hand moved {drift:.2f} mm from start, orientation error {tilt:.2f} deg")
        print(f"largest joint speed seen: {max_speed:.3f} rad/s")
        if pad is not None:
            pad.close()
        p.disconnect()


if __name__ == "__main__":
    main()