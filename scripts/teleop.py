import numpy as np
from scripts.scene import DT

DEADZONE = 0.08

def stick_rate(axes, buttons):
    """Rate mapping, seen from behind the robots, one stick per hand.

    Left hand: left stick in the table plane, buttons 11 / 12 (D-pad up / down) for up / down.
    Right hand: right stick in the table plane, buttons 3 / 0 (Triangle / Cross) for up / down.
    """
    dz = [0.0 if abs(a) < DEADZONE else a for a in axes]
    #print("axes", axes, "buttons", buttons)
    return {"left":np.array([ -dz[1], -dz[0],1 if buttons[11] else -1 if buttons[12] else 0]),
            "right":np.array([-dz[3],-dz[2],1 if buttons[3] else -1 if buttons[0] else 0])}   # stick up = away (+x), stick right = right (-y)


PAD_SPEED = 0.10    # hand-target speed at full stick deflection (m/s)
E_MAX = 0.05        # the target may lead the hand by at most this much (m); stops target windup

def update_target(target,states,name,inputs):
    axes, buttons = inputs
    x_d = target + PAD_SPEED * DT * stick_rate(axes, buttons)[name]
    lead = x_d - states["x"]
    if np.linalg.norm(lead) > E_MAX:
        x_d = states["x"] + E_MAX * lead / np.linalg.norm(lead)
    return x_d