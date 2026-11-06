"""One trial: the left Franka holds the socket, the right Franka holds the peg, both under Cartesian impedance control.

Each hand holds its start pose; with --pad the gamepad moves both hands' targets (see scripts/teleop.py).
A grasp is released if its constraint force goes over a threshold.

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

import argparse
import time

import numpy as np
import pybullet as p



def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gui", action="store_true", help="open the PyBullet window")
    parser.add_argument("--pad", action="store_true", help="move both hands' targets with the gamepad")
    parser.add_argument("--seconds", type=float, default=60.0, help="simulated time to run")
    args = parser.parse_args()

    robots, tools = build_scene(args.gui)
    targets = {}
    for name, robot in robots.items():
        s = read_state(robot)
        targets[name] = [s["x"].copy(), s["R"].copy()]       # hold the start pose
    start = {name: t[0].copy() for name, t in targets.items()}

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
            if args.gui:
                time.sleep(DT)                                # roughly real time
    except KeyboardInterrupt:
        pass
    finally:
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