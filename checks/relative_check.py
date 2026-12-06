"""Finite-difference check of the relative Jacobian J_R and the placement Jacobian J_2 (explainer 2.3, 6.1).

Puts both arms at random joint angles, picks random joint speeds dq, moves the joints by +-dq*h and compares
the central difference of p_R, R_R, the midpoint and R_A with J dq. The error should shrink like h^2 until it
reaches PyBullet's float noise on link poses (about 1e-7 m, so the floor is near 1e-7/h).
For contrast it also scores the "simple" form [-J_A, J_B] (explainer 2.3), which should fail.
Run from code/:  pixi run python checks/relative_check.py
"""
import pathlib
import sys

import numpy as np
import pybullet as p

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import build_scene
from scripts.robot import read_state, ARM
from scripts.relative import relative_pose, relative_jacobian, placement_jacobian, midpoint, log_so3

arms, _ = build_scene(False, tilts=(45, -90))
rng = np.random.default_rng(0)


def set_q(q14):
    for j, qj in zip(ARM, q14[:7]):
        p.resetJointState(arms["left"], j, qj)
    for j, qj in zip(ARM, q14[7:]):
        p.resetJointState(arms["right"], j, qj)


def measure(q14):
    set_q(q14)
    sA, sB = read_state(arms["left"]), read_state(arms["right"])
    pR, RR = relative_pose(sA, sB)
    return pR, RR, midpoint(sA, sB), sA["R"]


q_start = np.array([p.getJointState(a, j)[0] for a in (arms["left"], arms["right"]) for j in ARM])
worst = {}
worst_simple = 0.0
for trial in range(5):
    q0 = q_start + rng.uniform(-0.3, 0.3, 14)
    dq = rng.uniform(-1, 1, 14)
    set_q(q0)
    sA, sB = read_state(arms["left"]), read_state(arms["right"])
    an = np.concatenate([relative_jacobian(sA, sB) @ dq, placement_jacobian(sA, sB) @ dq])
    simple = np.vstack([np.hstack([-sA["J"][:3], sB["J"][:3]]), np.hstack([-sA["J"][3:], sB["J"][3:]])])
    for h in (1e-2, 3e-3, 1e-3):
        pRp, RRp, pmp, RAp = measure(q0 + h * dq)
        pRm, RRm, pmm, RAm = measure(q0 - h * dq)
        fd = np.concatenate([(pRp - pRm) / (2 * h), log_so3(RRp @ RRm.T) / (2 * h),   # spatial rate of R_R, in A's frame
                             (pmp - pmm) / (2 * h), log_so3(RAp @ RAm.T) / (2 * h)])
        err = np.abs(fd - an)
        rel = err.max() / np.abs(an).max()
        worst[h] = max(worst.get(h, 0.0), rel)
        if h == 1e-3:
            worst_simple = max(worst_simple, np.abs(fd[:6] - simple @ dq).max() / np.abs(an[:6]).max())
        print(f"trial {trial}, h = {h:.0e}: relative error {rel:.1e} (p_R {err[:3].max():.1e}, w_R {err[3:6].max():.1e},"
              f" midpoint {err[6:9].max():.1e}, w_A {err[9:].max():.1e})")
ok = worst[1e-3] < 1e-3 and worst_simple > 0.05
print("worst relative error:", {f"{h:.0e}": f"{e:.1e}" for h, e in worst.items()},
      f"| simple form [-J_A, J_B] at h = 1e-3: {worst_simple:.2f}", "->", "PASS" if ok else "FAIL")
