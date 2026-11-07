"""Trial measures for the peg-in-socket task (the measures of the Phase 2 report, Section 5.4).

Success: the peg tip is inside the hole and at least TARGET_DEPTH below the socket rim, within the
time limit, with both grasps still attached. All times are simulated time.
"""
import csv
import os
from datetime import datetime

import numpy as np
import pybullet as p

from scripts.robot import EE_LINK
from scripts.scene import BOX_SIZE, HOLE_HALF_SIZE, WALL_HALF_HEIGHT

TARGET_DEPTH = 0.03                   # success depth below the rim (m); the socket walls are 2*WALL_HALF_HEIGHT = 0.04 m tall
RIM = 2 * WALL_HALF_HEIGHT            # rim height in the socket frame (the hole opens along the socket's +z)


def pose(body):
    pos, quat = p.getBasePositionAndOrientation(body)            # PyBullet reports the base's centre of mass
    return np.array(pos), np.array(p.getMatrixFromQuaternion(quat)).reshape(3, 3)


class TrialMetrics:
    def __init__(self, tools):
        # Cache what each grasp holds now, so the drift can still be measured after a grasp is removed.
        self.grasps = {}
        for name, c in tools.items():
            info = p.getConstraintInfo(c)
            self.grasps[name] = {"arm": info[0], "obj": info[2], "pivot": np.array(info[6]), "max_drift": 0.0}
        self.peg = self.grasps["right"]["obj"]
        self.socket = self.grasps["left"]["obj"]
        self.socket_start = pose(self.socket)[0]
        self.t = 0.0
        self.first_contact = None
        self.success_time = None
        self.peak_force = 0.0
        self.force_sum = 0.0
        self.contact_steps = 0
        self.max_depth = 0.0
        self.max_socket_disp = 0.0

    def depth(self):
        """How far the peg tip is below the socket rim (m), or 0 while the tip is not over the hole."""
        p_peg, R_peg = pose(self.peg)
        p_s, R_s = pose(self.socket)
        tip = p_peg + R_peg @ np.array([0.0, 0.0, BOX_SIZE[2]])     # the peg's +z end points at the socket
        tip_s = R_s.T @ (tip - p_s)                                  # tip in the socket frame
        if max(abs(tip_s[0]), abs(tip_s[1])) > HOLE_HALF_SIZE:
            return 0.0
        return max(0.0, RIM - tip_s[2])

    def step(self, dt, grasps_ok):
        """Update the measures after one physics step. Returns True once the trial has succeeded."""
        self.t += dt
        contacts = p.getContactPoints(bodyA=self.peg, bodyB=self.socket)
        if contacts:
            force = sum(c[9] for c in contacts)                      # total normal force, peg on socket (N)
            if self.first_contact is None:
                self.first_contact = self.t
            self.peak_force = max(self.peak_force, force)
            self.force_sum += force
            self.contact_steps += 1
        self.max_socket_disp = max(self.max_socket_disp, float(np.linalg.norm(pose(self.socket)[0] - self.socket_start)))
        for g in self.grasps.values():                               # part position relative to where the grasp holds it
            hand = p.getLinkState(g["arm"], EE_LINK)
            R_hand = np.array(p.getMatrixFromQuaternion(hand[5])).reshape(3, 3)
            held_at = np.array(hand[4]) + R_hand @ g["pivot"]
            g["max_drift"] = max(g["max_drift"], float(np.linalg.norm(pose(g["obj"])[0] - held_at)))
        d = self.depth()
        self.max_depth = max(self.max_depth, d)
        if self.success_time is None and grasps_ok and d >= TARGET_DEPTH:
            self.success_time = self.t
        return self.success_time is not None

    def summary(self, outcome, mode, wall_time, **trial_settings):
        """One row of measures. alignment_time_s is empty when the peg never touched the socket."""
        align = None if self.success_time is None or self.first_contact is None else self.success_time - self.first_contact
        mean_force = self.force_sum / self.contact_steps if self.contact_steps else 0.0
        return {
            "date": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "mode": mode,
            **trial_settings,
            "outcome": outcome,
            "sim_time_s": round(self.t, 2),
            "wall_time_s": round(wall_time, 1),
            "success_time_s": "" if self.success_time is None else round(self.success_time, 2),
            "alignment_time_s": "" if align is None else round(align, 2),
            "max_depth_mm": round(self.max_depth * 1000, 1),
            "peak_contact_force_N": round(self.peak_force, 1),
            "mean_contact_force_N": round(mean_force, 1),
            "socket_displacement_mm": round(self.max_socket_disp * 1000, 1),
            "peg_drift_mm": round(self.grasps["right"]["max_drift"] * 1000, 1),
            "socket_drift_mm": round(self.grasps["left"]["max_drift"] * 1000, 1),
        }


def append_csv(path, row):
    """Append one trial as a row; write the header if the file is new."""
    new = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row))
        if new:
            writer.writeheader()
        writer.writerow(row)
