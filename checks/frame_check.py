"""Where the Panda fingers close, in the EE frame, and the two hands' closing axes in the project scene (explainer G3).
Run from code/:  pixi run python checks/frame_check.py"""
import sys, pathlib; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import numpy as np, pybullet as p, pybullet_data
p.connect(p.DIRECT); p.setAdditionalSearchPath(pybullet_data.getDataPath())
r = p.loadURDF("franka_panda/panda.urdf", useFixedBase=True)
for j in range(p.getNumJoints(r)):
    i = p.getJointInfo(r, j)
    print(j, i[1].decode(), "link:", i[12].decode(), "type", i[2], "axis(in own link frame)", np.round(i[13], 3), "parent", i[16])
for f in (9, 10):
    p.resetJointState(r, f, 0.04)
ee = p.getLinkState(r, 11, computeForwardKinematics=True)
Ree = np.array(p.getMatrixFromQuaternion(ee[5])).reshape(3, 3)
pee = np.array(ee[4])
for f in (9, 10):
    ls = p.getLinkState(r, f, computeForwardKinematics=True)
    Rf = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
    axis_w = Rf @ np.array(p.getJointInfo(r, f)[13])
    print(f"finger {f}: joint axis in EE frame {np.round(Ree.T @ axis_w, 3)}, finger origin in EE frame {np.round(Ree.T @ (np.array(ls[4]) - pee), 4)}")

# The two hands in the project scene
p.disconnect()
from scripts import scene
from scripts.robot import read_state
arms, cons = scene.build_scene(False)
s = {k: read_state(v) for k, v in arms.items()}
for k in ("left", "right"):
    R = s[k]["R"]
    print(k, "pos", np.round(s[k]["x"], 3), "| closing axis (EE y) in world", np.round(R[:, 1], 3), "| approach (EE z)", np.round(R[:, 2], 3))
cA, cB = s["left"]["R"][:, 1], s["right"]["R"][:, 1]
print("|cA . cB| =", round(abs(cA @ cB), 4), " offset of right hand along cA (m):", round(cA @ (s["right"]["x"] - s["left"]["x"]), 4))
print("R_A^T R_B =\n", np.round(s["left"]["R"].T @ s["right"]["R"], 3))
