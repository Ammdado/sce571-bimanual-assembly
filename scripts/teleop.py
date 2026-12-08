import numpy as np
from scipy.spatial.transform import Rotation as Rot

from scripts.scene import DT

DEADZONE = 0.08

# DS4 ("PS4 Controller") numbers in pygame. Axes from the code README section 8; buttons from pygame's PS4 layout,
# consistent with 11/12 and 3/0 used below. To confirm on this pad: `pixi run pad-test`, press each button.
BTN_CROSS, BTN_CIRCLE, BTN_SQUARE, BTN_TRIANGLE = 0, 1, 2, 3
BTN_OPTIONS = 6                       # the "start" button: switches between shared and full teleop
BTN_DPAD_UP, BTN_DPAD_DOWN = 11, 12
AX_L2, AX_R2 = 4, 5                   # triggers rest at -1 (or 0 before first touched), +1 fully pressed
BTN_COINCIDE = BTN_SQUARE             # shared mode: make the pad planes coincide (explainer 5.5)
BTN_INSERT = BTN_CIRCLE               # shared mode: insert on / off (freezes the insertion axis, 4.5)


def stick_rate(axes, buttons):
    """Rate mapping, seen from behind the robots, one stick per hand.

    Left hand: left stick in the table plane, buttons 11 / 12 (D-pad up / down) for up / down.
    Right hand: right stick in the table plane, buttons 3 / 0 (Triangle / Cross) for up / down.
    """
    dz = [0.0 if abs(a) < DEADZONE else a for a in axes]
    #print("axes", axes, "buttons", buttons)
    return {"left":np.array([ -dz[1], -dz[0],1 if buttons[11] else -1 if buttons[12] else 0]),
            "right":np.array([-dz[3],-dz[2],1 if buttons[3] else -1 if buttons[0] else 0])}   # stick up = away (+x), stick right = right (-y)


PAD_SPEED = 0.08    # hand-target speed at full stick deflection (m/s); 0.10 until 2026-12-08 (and in the pilot)
E_MAX = 0.05        # the target may lead the hand by at most this much (m); stops target windup

def update_target(target,states,name,inputs):
    axes, buttons = inputs
    x_d = target + PAD_SPEED * DT * stick_rate(axes, buttons)[name]
    lead = x_d - states["x"]
    if np.linalg.norm(lead) > E_MAX:
        x_d = states["x"] + E_MAX * lead / np.linalg.norm(lead)
    return x_d


# ---------- full teleop: 12 DOF, L2 / R2 switch a hand from translation to rotation ----------
TURN_SPEED = 0.4    # hand rotation speed at full deflection (rad/s); 0.5 until 2026-12-08
E_ROT_MAX = 0.3     # the target orientation may lead the hand by at most this angle (rad)


def triggers(axes):
    """(L2 held, R2 held). Threshold 0: the triggers rest at -1, or read 0 before they are first touched."""
    return (len(axes) > AX_L2 and axes[AX_L2] > 0.0), (len(axes) > AX_R2 and axes[AX_R2] > 0.0)


def full_rates(axes, buttons):
    """Per hand (linear rate, angular rate), each a 3-vector at full deflection = 1.

    Without its trigger, a hand's three inputs (stick_rate) move it in world x, y, z as before.
    With its trigger held (L2 for the left hand, R2 for the right), the same three inputs turn it in place about the
    world axes instead: stick up/down -> z, stick left/right -> x, D-pad or Triangle/Cross -> y (2026-12-08).
    Stick up moves the fingertips away from the operator (up in the top view, as in shared mode) when the hands face
    each other, so its sign is opposite for the two hands (left +z, right -z). Stick right turns the hand clockwise
    in the main view (+x). D-pad up and Triangle tip the hand's upper side away from the operator (+y).
    Before 2026-12-08 these were the hand's own axes; changed after the first user trials.
    """
    u = stick_rate(axes, buttons)
    held = dict(zip(("left", "right"), triggers(axes)))
    zero = np.zeros(3)
    turn = {name: np.array([-v[1], v[2], v[0] if name == "left" else -v[0]]) for name, v in u.items()}
    return {name: (zero, turn[name]) if held[name] else (u[name], zero) for name in ("left", "right")}


def update_pose_target(target, state, lin_rate, ang_rate):
    """Integrate one hand's target pose [x_d, R_d]: linear and angular rate in world axes. The hand turns
    about its own grasp point: R_d <- exp(w dt) R_d. Both leads are capped (E_MAX, E_ROT_MAX) so the target can't wind up."""
    x_d, R_d = target
    x_d = x_d + PAD_SPEED * DT * lin_rate
    lead = x_d - state["x"]
    if np.linalg.norm(lead) > E_MAX:
        x_d = state["x"] + E_MAX * lead / np.linalg.norm(lead)
    if np.any(ang_rate):
        R_d = Rot.from_rotvec(TURN_SPEED * DT * ang_rate).as_matrix() @ R_d
    err = Rot.from_matrix(state["R"].T @ R_d).as_rotvec()          # hand -> target, hand frame
    ang = np.linalg.norm(err)
    if ang > E_ROT_MAX:
        R_d = state["R"] @ Rot.from_rotvec(err * E_ROT_MAX / ang).as_matrix()
    return [x_d, R_d]


# ---------- shared mode: the operator's 3 DOF in the common plane ----------
def shared_rates(axes):
    """(vx, vz, w) at full deflection = 1, in the socket hand's in-plane axes (explainer 4.4):
    left stick up/down -> along A's x (world x, away from the camera), left stick right/left -> along A's
    approach axis z (B away from / toward A), right stick up/down -> rotation of B about the plane normal: stick up
    moves the peg's tip (and the socket's opening, both hands turn) up in the top view. Left/right until 2026-12-08."""
    dz = [0.0 if abs(a) < DEADZONE else a for a in axes]
    return np.array([-dz[1], dz[0], dz[3]])


class ButtonEdges:
    """Rising edges, so a held button acts once."""

    def __init__(self):
        self.prev = None

    def update(self, buttons):
        now = [bool(b) for b in buttons]
        prev = self.prev if self.prev is not None and len(self.prev) == len(now) else [False] * len(now)
        self.prev = now
        return {i for i, (a, b) in enumerate(zip(prev, now)) if b and not a}
