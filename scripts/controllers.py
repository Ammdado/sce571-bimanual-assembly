# imports
import numpy as np
from scripts.robot import TAU_MAX


# controller parameters
KP = np.diag([400.0, 400.0, 400.0])   # translational stiffness (N/m)
DP = np.diag([40.0, 40.0, 40.0])      # translational damping (N s/m)
KR = 20.0                             # rotational stiffness (N m/rad)
DR = np.diag([2.0, 2.0, 2.0])         # rotational damping (N m s/rad)
B = 0.5                               # joint damping, also damps the elbow's self-motion (N m s/rad)

# function
def impedance_torque(s, x_d, R_d, g_tool=0.0):
    """Spring and damper at the hand, mapped to joints by J^T, plus gravity compensation.

    g_tool: extra gravity torques for a held object (robot.tool_gravity); the arm's own are in s["g"].
    """
    v, w = s["twist"][:3], s["twist"][3:]
    e_p = x_d - s["x"]
    e_R = 0.5 * vee(R_d.T @ s["R"] - s["R"].T @ R_d)       # = sin(theta) * axis
    force = KP @ e_p - DP @ v
    moment = -KR * s["R"] @ e_R - DR @ w
    tau = s["J"].T @ np.concatenate([force, moment]) + s["g"] + g_tool - B * s["dq"]
    return np.clip(tau, -TAU_MAX, TAU_MAX)

# inverse of the squew operator, mapping a skew-symmetric matrix to a vector
def vee(S):
    return np.array([S[2, 1], S[0, 2], S[1, 0]])