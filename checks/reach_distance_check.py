"""Which hand distances are reachable after the start button, per common tilt about the camera axis (explainer 7.2).
Hands facing each other, pad planes coinciding, placed symmetrically about a centre (default (0.35, 0, 1.15),
the placement chosen on 2026-12-03 for 8 cm table clearance; the first table used (0.5, 0, 1.127)). Run from code/:
    pixi run python checks/reach_distance_check.py [--centre X Z]"""
import sys, pathlib, numpy as np, pybullet as p, pybullet_data
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import load_panda
from scripts.robot import EE_LINK, ARM
p.connect(p.DIRECT); p.setAdditionalSearchPath(pybullet_data.getDataPath())
import argparse
ap = argparse.ArgumentParser(); ap.add_argument('--centre', nargs=2, type=float, default=[0.35, 1.15])
CX, CZ = ap.parse_args().centre
TOP = 0.646; H = 1.127
CENTRE = np.array([CX, 0.0, CZ])
BASE = {"left": [0.0, 0.3, TOP], "right": [0.0, -0.3, TOP]}
R0 = {"left": Rot.from_euler("x", 90, degrees=True).as_matrix(), "right": Rot.from_euler("x", -90, degrees=True).as_matrix()}
LO = [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]; HI = [2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]
def ok(arm, pos, Rm):
    r = load_panda(BASE[arm], ee_pose=list(pos), ee_Rot=Rm)
    ls = p.getLinkState(r, EE_LINK, computeForwardKinematics=True)
    ep = np.linalg.norm(np.array(ls[4]) - pos)
    eR = np.degrees(np.linalg.norm(Rot.from_matrix(np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3).T @ Rm).as_rotvec()))
    q = [p.getJointState(r, j)[0] for j in ARM]; p.removeBody(r)
    return ep < 0.005 and eR < 2 and all(LO[i] - 1e-3 <= q[i] <= HI[i] + 1e-3 for i in range(7))
dists = [0.2, 0.3, 0.4, 0.5, 0.6, 0.8]
print(f"common tilt about the camera axis (world x); hands symmetric about ({CX}, 0, {CZ}); separation along the plane")
print("tilt   sep. direction        " + "  ".join(f"{d:.1f}m" for d in dists))
for f in (-90, -45, 0, 45, 90):
    Rt = Rot.from_euler("x", f, degrees=True).as_matrix()
    dirs = [("in the tilted plane", None)]
    if abs(f) == 90: dirs.append(("along x (depth)", np.array([1.0, 0, 0])))
    for name, dv in dirs:
        row = []
        for d in dists:
            RA, RB = Rt @ R0["left"], Rt @ R0["right"]
            if name.startswith("along x"):     # turn both hands in the plane (about their closing axis) to face along x
                RA = RA @ Rot.from_euler("y", 90, degrees=True).as_matrix(); RB = RB @ Rot.from_euler("y", -90, degrees=True).as_matrix()
            aA = RA[:, 2]                          # A's pointing (approach) axis; B goes where A points, so they face
            pA, pB = CENTRE - d / 2 * aA, CENTRE + d / 2 * aA
            assert RB[:, 2] @ aA < -0.99 and abs(RA[:, 1] @ (pB - pA)) < 1e-9   # facing, coincident planes
            row.append(" ok " if ok("left", pA, RA) and ok("right", pB, RB) else " -- ")
        print(f"{f:+4d}   {name:21s}" + "  ".join(row))
