"""After the start button: does the peg already point at the hole? (explainer 7.3)
Run from code/:  pixi run python checks/after_button_check.py"""
import numpy as np, pybullet as p
from scipy.spatial.transform import Rotation as Rot
p.connect(p.DIRECT)
# camera used in build_scene: distance 1.6, yaw -90, pitch -30, target [0.4, 0, top]
V = np.array(p.computeViewMatrixFromYawPitchRoll([0.4, 0, 0.626], 1.6, -90, -30, 0, 2)).reshape(4, 4).T
print("camera looks along (world):", np.round(-V[2, :3], 3), " screen-right:", np.round(V[0, :3], 3), " screen-up:", np.round(V[1, :3], 3))

H = 1.127
Rx = lambda a: Rot.from_euler("x", a, degrees=True).as_matrix()
Ry = lambda a: Rot.from_euler("y", a, degrees=True).as_matrix()
yh, zh = np.array([0, 1.0, 0]), np.array([0, 0, 1.0])
def button(pA, RA, pB, RB):
    """Button target (explainer 5.5): remove the tilt, put B on A's plane 0.8 m away, keep the hands facing."""
    p0, R0 = RA.T @ (pB - pA), RA.T @ RB
    b = R0 @ yh
    cands = []
    for sg in (+1.0, -1.0):                                   # the fingers are symmetric: either sign is a valid plane
        k = np.cross(b, sg * yh); s = np.linalg.norm(k)
        ang = np.arccos(np.clip(sg * yh @ b, -1, 1))
        if s < 1e-9:                                          # b already on +-y (0) or opposite (pi): rotate about A's x
            k, s = np.array([1.0, 0, 0]), 1.0
        Rs = Rot.from_rotvec(k / s * ang).as_matrix() @ R0
        cands.append(((Rs @ zh) @ zh < 0, -ang, Rs))         # facing first, then the smaller rotation
    Rs = max(cands, key=lambda c: (c[0], c[1]))[2]
    par = p0 - (yh @ p0) * yh
    ps = 0.8 * par / np.linalg.norm(par) if np.linalg.norm(par) > 1e-9 else np.full(3, np.nan)
    return p0, ps, Rs
for name, T in (("x (camera axis)", Rx), ("y (left-right on screen)", Ry)):
    print(f"\ntilt about world {name}: peg axis = B's z, hole axis = A's z, both through the grasp points")
    for fa in (-90, -45, 0, 45, 90):
        for fb in (-90, -45, 0, 45, 90):
            RA, RB = T(fa) @ Rx(90), T(fb) @ Rx(-90)
            p0, ps, Rs = button(np.array([0.5, 0.2, H]), RA, np.array([0.5, -0.2, H]), RB)
            ang = np.degrees(np.arccos(np.clip(-(Rs @ zh) @ zh, -1, 1)))          # peg axis vs hole axis (facing)
            lat = np.linalg.norm(ps - (ps @ zh) * zh)                              # B's distance from the hole's axis line
            print(f"  A {fa:+4d}, B {fb:+4d}: normal offset before {abs(yh @ p0)*100:5.1f} cm | after button: axes off by {ang:5.1f} deg, B {lat*100:5.1f} cm off the hole axis, B at {np.round(ps,2)}")
