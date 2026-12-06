"""A stand-in for the gamepad (same read / vibrate / close interface) for headless tests of run_teleop.py.

Scenarios:
  hold      no input
  coincide  presses the coincide button at 0.2 s, then nothing
  shared    coincide; then a simple "operator" lines the peg up with the hole (it reads the true peg and socket
            poses, which the controller never does), presses insert, and pushes the peg in
  shared-miss  the same, but the operator first lines up 3 mm off the axis (more than the 2 mm clearance), pushes
            onto the rim for 1.5 s, switches insert off, realigns and tries again: tests contact, f_R and the rumble
  full      full teleop script: right hand forward 1 s, then turned about its own x 1 s (R2 held), coincide and
            insert presses (must do nothing), Options to shared and back, left hand turned about its own z 1 s
            (L2 held + D-pad up)
"""
import numpy as np
import pybullet as p

from scripts import teleop
from scripts.metrics import RIM
from scripts.reference import OP_SPEED, OP_TURN
from scripts.relative import Y_HAT
from scripts.scene import BOX_SIZE

K_LAT, K_AX, K_PSI = 5.0, 3.0, 2.0      # operator gains (1/s)
STANDOFF = RIM + 0.015                  # where the operator holds the peg tip before inserting: 15 mm above the rim (m)
V_PUSH = 0.03                           # insertion speed the operator asks for (m/s)
LAT_TOL = 1e-3                          # in-plane offset from the hole axis the operator accepts before inserting (m)
FULL_SCRIPT = [                         # (start s, end s, what) for the "full" scenario
    (0.3, 1.3, "forward"), (1.6, 2.6, "turn"), (2.8, 2.85, "coincide"), (3.0, 3.05, "insert"),
    (3.3, 3.35, "options"), (4.3, 4.35, "options"), (5.4, 6.4, "turn_left_z")]


def _pose(body):
    pos, quat = p.getBasePositionAndOrientation(body)
    return np.array(pos), np.array(p.getMatrixFromQuaternion(quat)).reshape(3, 3)


def _shape(u):
    """Clip to the stick range; small commands are lifted past the deadzone, tiny ones dropped."""
    u = float(np.clip(u, -1.0, 1.0))
    if abs(u) < 0.02:
        return 0.0
    return float(np.sign(u) * max(abs(u), teleop.DEADZONE + 0.02))


class ScriptedPad:
    def __init__(self, scenario, session):
        self.sc, self.ses = scenario, session
        self.aligned_since = None
        self.insert_at = None           # when the current insert attempt started
        self.attempts = 0               # finished (failed) insert attempts
        self.press_until = -1.0         # hold the insert button until this time
        self.rumbles = 0

    def vibrate(self, strength=0.5, duration_ms=100):
        self.rumbles += 1
        return True

    def close(self):
        pass

    def read(self):
        t = self.ses.t
        axes = [0.0, 0.0, 0.0, 0.0, -1.0, -1.0]
        buttons = [False] * 16
        if self.sc == "coincide" and 0.2 <= t < 0.25:
            buttons[teleop.BTN_COINCIDE] = True
        elif self.sc in ("shared", "shared-miss"):
            self._operator(t, axes, buttons)
        elif self.sc == "full":
            for t0, t1, what in FULL_SCRIPT:
                if t0 <= t < t1:
                    if what == "forward":
                        axes[3] = -1.0                       # right stick up: right hand +x
                    elif what == "turn":
                        axes[3], axes[teleop.AX_R2] = -1.0, 1.0   # R2 held: the same input turns it about its own x
                    elif what == "turn_left_z":
                        axes[teleop.AX_L2] = 1.0                  # L2 held + D-pad up: left hand about its own z
                        buttons[teleop.BTN_DPAD_UP] = True
                    else:
                        buttons[{"coincide": teleop.BTN_COINCIDE, "insert": teleop.BTN_INSERT,
                                 "options": teleop.BTN_OPTIONS}[what]] = True
        return axes, buttons

    def _operator(self, t, axes, buttons):
        ses = self.ses
        if ses.state == "START" and t >= 0.2:
            buttons[teleop.BTN_COINCIDE] = (int(t / 0.05) % 2 == 0)          # press until the move starts
            return
        if ses.state not in ("ALIGN", "INSERT"):
            return
        sA = ses.states()["left"]
        RA, pA = sA["R"], sA["x"]
        ps, Rs = _pose(ses.socket)
        pp, Rp = _pose(ses.peg)
        a_s = RA.T @ Rs[:, 2]                                   # hole axis (out of the opening), A's frame
        c = RA.T @ (ps - pA)                                    # a point on the hole axis (socket base)
        a_p = RA.T @ Rp[:, 2]                                   # peg axis, towards its tip
        tip = RA.T @ (pp + Rp @ np.array([0.0, 0.0, BOX_SIZE[2]]) - pA)
        goal = -a_s
        dpsi = float(np.arctan2(Y_HAT @ np.cross(a_p, goal), a_p @ goal))
        e = tip - c
        along = float(e @ a_s)
        e_lat = e - along * a_s
        e_lat[1] = 0.0                                          # the operator only moves in the plane
        miss = self.sc == "shared-miss" and self.attempts == 0
        if miss:
            side = np.cross(Y_HAT, a_s)                         # in-plane direction across the hole axis
            e_lat = e_lat - 0.003 * side / np.linalg.norm(side)  # aim 3 mm off the axis
        if t < self.press_until:
            buttons[teleop.BTN_INSERT] = True
        if ses.state == "ALIGN":
            self.insert_at = None
            v = -K_LAT * e_lat + K_AX * (STANDOFF - along) * a_s
            # 1 mm (half the 2 mm clearance): at 0.5 mm the P command fell under the stick threshold and the
            # operator could stall just outside the tolerance (seen at tilts (-90, 90), peg at -90 deg)
            aligned = abs(dpsi) < np.radians(0.5) and np.linalg.norm(e_lat) < LAT_TOL and abs(along - STANDOFF) < 3e-3
            self.aligned_since = (self.aligned_since or t) if aligned else None
            if self.aligned_since is not None and t - self.aligned_since > 0.3 and t > self.press_until + 0.1:
                self.press_until = t + 0.05                     # insert on
                self.aligned_since = None
        else:
            if self.insert_at is None:
                self.insert_at = t
            v = -K_LAT * e_lat - V_PUSH * a_s
            if miss and t - self.insert_at > 1.5 and t > self.press_until + 0.1:
                self.press_until = t + 0.05                     # stuck on the rim: insert off, realign, try again
                self.attempts += 1
        v = ses.op.RA1.T @ RA @ v                               # the sticks act in frame A1 (A's frame when ALIGN began)
        axes[1] = _shape(-v[0] / OP_SPEED)                     # shared_rates: vx = -axis 1, vz = axis 0, w = axis 2
        axes[0] = _shape(v[2] / OP_SPEED)
        axes[2] = _shape(K_PSI * dpsi / OP_TURN)
