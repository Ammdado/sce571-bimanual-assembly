#!/usr/bin/env python3
"""Two Frankas on the course table, each holding its start pose with Cartesian impedance control.

A starting point for the bimanual project. It shows how to build a scene, switch the arms to
torque control, read their state and run a control loop. Edit the three numbered sections.

    python two_arm_template.py --gui            # watch it
    python two_arm_template.py --gui --pad      # move the right hand with the gamepad
    python two_arm_template.py --seconds 5      # headless; prints how well each arm held

Run it inside the course environment (conda activate franka-haptics), or with `pixi run` on a pixi setup.
The controller is per-arm Cartesian impedance (position and orientation) with gravity compensation; see README.md.
"""
import argparse
import time

import numpy as np
import pybullet as p
import pybullet_data

DT = 1.0 / 240.0                      # physics and control step (s), PyBullet's default
ARM = [0, 1, 2, 3, 4, 5, 6]           # the 7 arm joints
FINGERS = [9, 10]
MOVABLE = ARM + FINGERS               # PyBullet's dynamics calls want all 9 movable joints
EE_LINK = 11                          # panda_grasptarget: the point between the fingertips
TAU_MAX = np.array([87, 87, 87, 87, 12, 12, 12.0])   # joint torque limits from panda.urdf (N m)
Q_START = [0, -0.5, 0, -2.7, 0, 2.0, 0.8]           # same folded pose as the course scene


# ------------------------------------------------------------------ 1. SCENE (edit here)
def build_scene(gui):
    p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())   # folder with plane.urdf, table/, franka_panda/
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT)
    p.loadURDF("plane.urdf")
    table = p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True)
    top = p.getAABB(table, -1)[1][2]           # tabletop height, about 0.626 m
    if gui:                                     # view from behind the robots
        p.resetDebugVisualizerCamera(cameraDistance=1.6, cameraYaw=-90, cameraPitch=-30,
                                     cameraTargetPosition=[0.4, 0, top])
    # Side by side on the back edge of the table, both facing +x.
    return {
        "left": load_panda([0.0, 0.3, top + 0.02]),
        "right": load_panda([0.0, -0.3, top + 0.02]),
    }


def load_panda(base_pos, base_yaw=0.0):
    robot = p.loadURDF("franka_panda/panda.urdf", base_pos, p.getQuaternionFromEuler([0, 0, base_yaw]),
                       useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    for j, q in zip(ARM, Q_START):
        p.resetJointState(robot, j, q)
    for j in FINGERS:
        p.resetJointState(robot, j, 0.04)       # fingers open
    # Every joint starts with a velocity motor that fights applied torques. Switch it off on the arm so
    # TORQUE_CONTROL is the only actuation; the fingers keep a position servo.
    p.setJointMotorControlArray(robot, ARM, p.VELOCITY_CONTROL, forces=[0.0] * len(ARM))
    p.setJointMotorControlArray(robot, FINGERS, p.POSITION_CONTROL, targetPositions=[0.04, 0.04], forces=[20, 20])
    return robot


def read_state(robot):
    """Joint state, hand pose, Jacobian, gravity torques and hand twist for one arm."""
    states = p.getJointStates(robot, MOVABLE)
    q = [s[0] for s in states]
    dq = [s[1] for s in states]
    zeros = [0.0] * len(MOVABLE)
    hand = p.getLinkState(robot, EE_LINK, computeForwardKinematics=True)
    jac_v, jac_w = p.calculateJacobian(robot, EE_LINK, [0, 0, 0], q, dq, zeros)
    J = np.vstack([jac_v, jac_w])[:, :7]                                  # 6x7, arm columns only
    g = np.array(p.calculateInverseDynamics(robot, q, zeros, zeros))[:7]  # zero velocity and acceleration: g(q)
    dq_arm = np.array(dq[:7])
    return {
        "q": np.array(q[:7]), "dq": dq_arm,
        "x": np.array(hand[4]),                                            # hand position, world frame
        "R": np.array(p.getMatrixFromQuaternion(hand[5])).reshape(3, 3),   # hand orientation, world frame
        "J": J, "g": g,
        "twist": J @ dq_arm,                                               # [v; omega], world frame
    }


# ------------------------------------------------------------------ 2. CONTROLLER (edit here)
KP = np.diag([400.0, 400.0, 400.0])   # translational stiffness (N/m)
DP = np.diag([40.0, 40.0, 40.0])      # translational damping (N s/m)
KR = 20.0                             # rotational stiffness (N m/rad)
DR = np.diag([2.0, 2.0, 2.0])         # rotational damping (N m s/rad)
B = 0.5                               # joint damping, also damps the elbow's self-motion (N m s/rad)


def vee(S):
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


def impedance_torque(s, x_d, R_d):
    """Spring and damper at the hand, mapped to joints by J^T, plus gravity compensation."""
    v, w = s["twist"][:3], s["twist"][3:]
    e_p = x_d - s["x"]
    e_R = 0.5 * vee(R_d.T @ s["R"] - s["R"].T @ R_d)       # = sin(theta) * axis
    force = KP @ e_p - DP @ v
    moment = -KR * s["R"] @ e_R - DR @ w
    tau = s["J"].T @ np.concatenate([force, moment]) + s["g"] - B * s["dq"]
    return np.clip(tau, -TAU_MAX, TAU_MAX)


# ------------------------------------------------------------------ 3. LOOP AND GAMEPAD (edit here)
PAD_SPEED = 0.10    # hand-target speed at full stick deflection (m/s)
E_MAX = 0.05        # the target may lead the hand by at most this much (m); stops target windup
DEADZONE = 0.08


def stick_rate(axes):
    """Rate mapping, seen from behind the robots: left stick moves in the table plane, right stick up/down."""
    dz = [0.0 if abs(a) < DEADZONE else a for a in axes]
    return np.array([-dz[1], -dz[0], -dz[3]])   # stick up = away (+x), stick right = right (-y), right stick up = +z


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gui", action="store_true", help="open the PyBullet window")
    parser.add_argument("--pad", action="store_true", help="move the right hand's target with the gamepad")
    parser.add_argument("--seconds", type=float, default=60.0, help="simulated time to run")
    args = parser.parse_args()

    robots = build_scene(args.gui)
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
                axes, _buttons = pad.read()
                x_d = targets["right"][0] + PAD_SPEED * DT * stick_rate(axes)
                lead = x_d - states["right"]["x"]
                if np.linalg.norm(lead) > E_MAX:
                    x_d = states["right"]["x"] + E_MAX * lead / np.linalg.norm(lead)
                targets["right"][0] = x_d
            for name, robot in robots.items():
                tau = impedance_torque(states[name], *targets[name])
                p.setJointMotorControlArray(robot, ARM, p.TORQUE_CONTROL, forces=tau.tolist())
                max_speed = max(max_speed, float(np.abs(states[name]["dq"]).max()))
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
