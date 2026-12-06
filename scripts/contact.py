"""Contact wrench between the peg and the socket, from PyBullet's contact points (explainer 8.4).

f_R in Lee's law is the wrench conjugate to the relative velocity [pdot_R; omega_R]. The power of the contact
wrench is f.(v_B - v_A - w_A x r) + m_B.(w_B - w_A), so f_R is the force on the peg (the right hand's part) and
its moment about B's grasp point, both rotated into A's frame. (The explainer first said "about A's grasp point";
corrected 2026-12-05.)
"""
import numpy as np
import pybullet as p


def contact_wrench(peg, socket, point):
    """Total contact force on the peg from the socket, and its moment about `point`, world frame.

    getContactPoints(bodyA=peg, bodyB=socket): c[7] is the normal on B pointing from B to A, c[9] the normal force,
    c[10]/c[12] the friction forces along the directions c[11]/c[13]. The friction terms act on A with a minus sign
    (found with checks/contact_check.py: with a plus sign a peg resting under a sideways push came out with the
    push doubled instead of balanced).
    """
    f = np.zeros(3)
    m = np.zeros(3)
    for c in p.getContactPoints(bodyA=peg, bodyB=socket):
        fi = c[9] * np.array(c[7]) - c[10] * np.array(c[11]) - c[12] * np.array(c[13])
        f += fi
        m += np.cross(np.array(c[5]) - point, fi)
    return f, m


def relative_wrench(peg, socket, sA, sB):
    """f_R (6) for Lee's law: [R_A^T f; R_A^T m_B], m_B about B's grasp point."""
    f, m = contact_wrench(peg, socket, sB["x"])
    return np.concatenate([sA["R"].T @ f, sA["R"].T @ m])
