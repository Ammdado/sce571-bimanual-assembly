"""Sign and size of the contact wrench used for f_R (scripts/contact.py, explainer 8.4).

A fixed socket, opening up, and a free peg standing in it on the base plate. A small sideways push F (below the
friction limit) acts at the peg's centre of mass. At rest, the socket's contact force on the peg must balance
gravity and the push: f = -(m g + F), so friction is included with the right sign; and its moment about the
peg's centre of mass must be about zero (gravity and F act there).
Run from code/:  pixi run python checks/contact_check.py
"""
import pathlib
import sys

import numpy as np
import pybullet as p

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import socket_shapes, BOX_SIZE, DT
from scripts.contact import contact_wrench

p.connect(p.DIRECT)
p.setGravity(0, 0, -9.81)
p.setTimeStep(DT)
col, vis = socket_shapes()
socket = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=[0, 0, 0.5])
pc = p.createCollisionShape(p.GEOM_BOX, halfExtents=BOX_SIZE)
m = 0.1
peg = p.createMultiBody(baseMass=m, baseCollisionShapeIndex=pc, basePosition=[0, 0, 0.5 + BOX_SIZE[2] + 0.001])
ok = True
for push in ([0.0, 0.0, 0.0], [0.05, 0.0, 0.0], [0.0, -0.08, 0.0]):
    p.resetBasePositionAndOrientation(peg, [0, 0, 0.5 + BOX_SIZE[2] + 0.001], [0, 0, 0, 1])
    p.resetBaseVelocity(peg, [0, 0, 0], [0, 0, 0])
    fs, ms = [], []
    for k in range(1500):
        p.applyExternalForce(peg, -1, push, p.getBasePositionAndOrientation(peg)[0], p.WORLD_FRAME)
        p.stepSimulation()
        if k >= 1300:       # average over the last 0.2 s: Bullet's solver alternates by ~1 % between steps
            com = np.array(p.getBasePositionAndOrientation(peg)[0])
            f, mo = contact_wrench(peg, socket, com)
            fs.append(f)
            ms.append(mo)
    f, mo = np.mean(fs, axis=0), np.mean(ms, axis=0)
    expect = -(np.array([0, 0, -9.81 * m]) + np.array(push))
    err_f, err_m = np.abs(f - expect).max(), np.abs(mo).max()
    good = err_f < 2e-3 and err_m < 1e-3
    ok &= good
    print(f"push {push}: contact force on peg {np.round(f, 4)} (expected {np.round(expect, 4)}), moment about COM "
          f"{np.round(mo, 5)} N m, peg moved {np.linalg.norm(com[:2])*1000:.2f} mm sideways -> {'ok' if good else 'FAIL'}")
print("PASS" if ok else "FAIL")
