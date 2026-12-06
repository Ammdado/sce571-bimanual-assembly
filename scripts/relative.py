"""Relative kinematics of the two hands (explainer section 2), and small SO(3) helpers.

A = left hand (socket), B = right hand (peg). Everything relative is expressed in A's frame:
    p_R = R_A^T (p_B - p_A),   R_R = R_A^T R_B,
    xdot_R = [pdot_R; omega_R] = J_R [qdot_A; qdot_B],   J_R is 6x14.
The states sA, sB are robot.read_state dictionaries (world frame).
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from scripts.robot import skew
from scripts.controllers import vee


# ---------- SO(3) ----------
def exp_so3(phi):
    """Rotation matrix of the rotation vector phi (axis * angle)."""
    return Rot.from_rotvec(np.asarray(phi, dtype=float)).as_matrix()


def log_so3(Rm):
    """Rotation vector (axis * angle) of the rotation matrix Rm."""
    return Rot.from_matrix(Rm).as_rotvec()


def rot_error(R_d, Rm):
    """Orientation rows of "x_d - x", in the frame Rm and R_d are expressed in: -Rm e_R with
    e_R = 1/2 vee(R_d^T Rm - Rm^T R_d) (= sin(angle) * axis, explainer 2.4; controllers.impedance_torque uses the same)."""
    return -Rm @ (0.5 * vee(R_d.T @ Rm - Rm.T @ R_d))


# ---------- relative pose and Jacobian ----------
def relative_pose(sA, sB):
    RA = sA["R"]
    return RA.T @ (sB["x"] - sA["x"]), RA.T @ sB["R"]


def relative_jacobian(sA, sB):
    """J_R (6x14), columns [A's 7 joints, B's 7 joints] (explainer 2.3):
    J_R = diag(R_A^T, R_A^T) [[-J_vA + [r]x J_wA, J_vB], [-J_wA, J_wB]],  r = p_B - p_A."""
    RA = sA["R"]
    r = sB["x"] - sA["x"]
    JvA, JwA = sA["J"][:3], sA["J"][3:]
    JvB, JwB = sB["J"][:3], sB["J"][3:]
    top = np.hstack([-JvA + skew(r) @ JwA, JvB])
    bottom = np.hstack([-JwA, JwB])
    return np.vstack([RA.T @ top, RA.T @ bottom])


def stacked_dq(sA, sB):
    return np.concatenate([sA["dq"], sB["dq"]])


# ---------- placement task (explainer 6.1) ----------
def midpoint(sA, sB):
    return 0.5 * (sA["x"] + sB["x"])


def placement_jacobian(sA, sB):
    """J_2 = [J_m; J_oA] (6x14): midpoint velocity (world) and A's angular velocity (world)."""
    Jm = 0.5 * np.hstack([sA["J"][:3], sB["J"][:3]])
    JoA = np.hstack([sA["J"][3:], np.zeros((3, 7))])
    return np.vstack([Jm, JoA])


# ---------- the plane frame (explainer 4.4) ----------
Y_HAT = np.array([0.0, 1.0, 0.0])
Z_HAT = np.array([0.0, 0.0, 1.0])


def rot_y_rad(psi):
    c, s = np.cos(psi), np.sin(psi)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def flip(sigma):
    """R_0 of explainer 4.4: R_x(pi) when the closing axes are opposite (sigma = -1), else I."""
    return np.diag([1.0, -1.0, -1.0]) if sigma < 0 else np.eye(3)


def psi_of(R_R, sigma):
    """In-plane angle psi with R_R = R_y(psi) R_0 (exact once C1 holds; a projection otherwise)."""
    M = R_R @ flip(sigma).T
    return float(np.arctan2(M[0, 2], M[0, 0]))
