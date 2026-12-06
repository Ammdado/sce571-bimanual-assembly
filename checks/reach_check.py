"""IK reachability of the start-tilt experiment (explainer 7.2). Uses the project's own load_panda (same IK settings).
Run from code/:  pixi run python checks/reach_check.py"""
import sys, numpy as np, pybullet as p, pybullet_data
from scipy.spatial.transform import Rotation as Rot
import pathlib; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import load_panda
from scripts.robot import EE_LINK, ARM
p.connect(p.DIRECT); p.setAdditionalSearchPath(pybullet_data.getDataPath())
TOP = 0.626 + 0.02                      # tabletop + base offset used by build_scene (table AABB top ~0.626)
H = 1.127                               # hand height at the default start
BASE = {"left": [0.0, 0.3, TOP], "right": [0.0, -0.3, TOP]}
R0 = {"left": Rot.from_euler("x", 90, degrees=True).as_matrix(), "right": Rot.from_euler("x", -90, degrees=True).as_matrix()}
LO = [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]; HI = [2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]

def reach(arm, pos, Rm):
    r = load_panda(BASE[arm], ee_pose=list(pos), ee_Rot=Rm)
    ls = p.getLinkState(r, EE_LINK, computeForwardKinematics=True)
    ep = np.linalg.norm(np.array(ls[4]) - pos)
    eR = np.degrees(np.linalg.norm(Rot.from_matrix(np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3).T @ Rm).as_rotvec()))
    q = [p.getJointState(r, j)[0] for j in ARM]
    lim = all(LO[i] - 1e-3 <= q[i] <= HI[i] + 1e-3 for i in range(7))
    p.removeBody(r)
    ok = ep < 0.005 and eR < 2 and lim
    return ok, ep, eR

phis = [-90, -45, 0, 45, 90]
for axis in ("x", "y"):
    print(f"\n=== tilt about world {axis} ===")
    print("start poses (each hand tilted in place, hands 0.4 m apart):")
    for arm in ("left", "right"):
        row = []
        for f in phis:
            Rm = Rot.from_euler(axis, f, degrees=True).as_matrix() @ R0[arm]
            pos = np.array([0.5, 0.2 if arm == "left" else -0.2, H])
            ok, ep, eR = reach(arm, pos, Rm)
            row.append(f"{f:+d}:{'ok ' if ok else 'NO '}({ep*1000:.0f}mm,{eR:.0f}deg)")
        print(f"  {arm:5s} " + "  ".join(row))
    print("after the button (common tilt, coincident planes, grasp points 0.8 m apart, symmetric about (0.5,0,H)):")
    for f in phis:
        Rt = Rot.from_euler(axis, f, degrees=True).as_matrix()
        d = Rt @ np.array([0, 1.0, 0])            # in-plane direction closest to the old hand-to-hand line
        res = []
        for arm, sgn in (("left", 1), ("right", -1)):
            pos = np.array([0.5, 0, H]) + sgn * 0.4 * d
            ok, ep, eR = reach(arm, pos, Rt @ R0[arm])
            res.append(f"{arm} {'ok ' if ok else 'NO '}at {np.round(pos,2)} ({ep*1000:.0f}mm,{eR:.0f}deg)")
        print(f"  {f:+d}: " + " | ".join(res))
