"""Picture of the 90-degree start tilt (about the camera axis, world x) and the poses after the start button.

Three cases, both hands tilted +90 deg about world x:
  start  : each hand tilted in place (pad planes parallel, 40 cm apart)
  0.8    : after the button, planes coincide, grasp points 0.8 m apart (out of reach)
  0.3    : after the button, planes coincide, grasp points 0.3 m apart, pair centred at (0.35, 0, 1.15) (reachable)

Run from code/:
  pixi run python checks/show_tilt90.py                 -> renders figures/2026-12-03-tilt90.png
  pixi run python checks/show_tilt90.py --gui --case 0.3  -> opens that case in the PyBullet window (orbit with the mouse)
"""
import argparse, pathlib, sys, time
import numpy as np, pybullet as p, pybullet_data
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from scripts.scene import load_panda, Load_peg, load_hole, BOX_SIZE
from scripts.robot import EE_LINK

H = 1.127                                     # hand height at the default start (m)
TILT = Rot.from_euler("x", 90, degrees=True).as_matrix()
RA = TILT @ Rot.from_euler("x", 90, degrees=True).as_matrix()    # left hand (A, socket): default start orientation, tilted
RB = TILT @ Rot.from_euler("x", -90, degrees=True).as_matrix()   # right hand (B, peg)
CASES = {
    "start": ("Start: both hands tilted 90 deg in place", [0.5, 0.2, H], [0.5, -0.2, H]),
    "0.8": ("After the button, 0.8 m apart (centred at x 0.50, z 1.127)", [0.5, 0.0, H + 0.4], [0.5, 0.0, H - 0.4]),
    "0.3": ("After the button, 0.3 m apart (centred at x 0.35, z 1.15)", [0.35, 0.0, 1.15 + 0.15], [0.35, 0.0, 1.15 - 0.15]),
}
VIEWS = {   # (eye, target): the first looks the same way as the GUI camera in build_scene (along x, 30 deg down)
    "Seen along the camera axis": ([-1.2, 0.0, 2.05], [0.5, 0.0, 1.07]),   # same direction as the GUI camera, aimed at the hands
    "Seen from the front left": ([1.75, 1.05, 1.55], [0.45, 0.0, 1.0]),
}
W, HPX = 640, 520


def font(size):
    try:
        return ImageFont.truetype("arial.ttf", size)
    except OSError:
        return ImageFont.load_default()
BLUE, ORANGE = (40, 110, 230), (240, 140, 20)


def build(case, gui=False):
    p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")
    table = p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True)
    top = p.getAABB(table, -1)[1][2]
    _, pA, pB = CASES[case]
    left = load_panda([0.0, 0.3, top + 0.02], ee_pose=pA, ee_Rot=RA)
    right = load_panda([0.0, -0.3, top + 0.02], ee_pose=pB, ee_Rot=RB)
    hole, peg = load_hole(left), Load_peg(right)
    hands = {}
    for name, arm, body, off, target in (("A", left, hole, 0.0, pA), ("B", right, peg, BOX_SIZE[2] - 0.01, pB)):
        ls = p.getLinkState(arm, EE_LINK, computeForwardKinematics=True)
        R = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
        x = np.array(ls[4])
        # put the part where the grasp constraint holds it: offset along the hand's own z axis
        p.resetBasePositionAndOrientation(body, x + R @ [0, 0, off], ls[5])
        # marker at the commanded grasp point: green if reached, red if the IK missed it
        miss = np.linalg.norm(x - target)
        col = [0.1, 0.8, 0.1, 1] if miss < 0.005 else [0.9, 0.1, 0.1, 1]
        p.createMultiBody(baseVisualShapeIndex=p.createVisualShape(p.GEOM_SPHERE, radius=0.018, rgbaColor=col),
                          basePosition=target)
        hands[name] = {"x": x, "R": R, "miss": miss}
    p.performCollisionDetection()
    gap = lambda a, b: min([c[8] for c in p.getClosestPoints(a, b, 0.5)] or [0.5])
    # arm links 1..11 only: the base (link -1) and link 0 sit on the table by design
    link_gap = lambda arm: min(min([c[8] for c in p.getClosestPoints(arm, table, 0.5, linkIndexA=k)] or [0.5]) for k in range(1, 12))
    hands["clear"] = {"arms": gap(left, right), "table": min(link_gap(left), link_gap(right)),
                      "parts": min(gap(left, peg), gap(right, hole), gap(peg, hole))}
    return hands


def project(pts, V, P):
    out = []
    for q in pts:
        c = P @ V @ np.append(q, 1.0)
        n = c[:3] / c[3]
        out.append(((n[0] + 1) / 2 * W, (1 - n[1]) / 2 * HPX))
    return out


def render(hands, eye, target):
    Vl = p.computeViewMatrix(eye, target, [0, 0, 1])
    Pl = p.computeProjectionMatrixFOV(50, W / HPX, 0.05, 6.0)
    img = p.getCameraImage(W, HPX, Vl, Pl, renderer=p.ER_TINY_RENDERER, lightDirection=[1, 1, 2], shadow=0)[2]
    im = Image.fromarray(np.reshape(img, (HPX, W, 4)).astype(np.uint8)).convert("RGBA")
    V, P = np.array(Vl).reshape(4, 4).T, np.array(Pl).reshape(4, 4).T
    over = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(over)
    fnt = font(22)
    for name, col in (("A", BLUE), ("B", ORANGE)):
        x, R = hands[name]["x"], hands[name]["R"]
        s = 0.22                                       # half-size of the drawn pad plane (m)
        corners = [x + s * (a * R[:, 0] + b * R[:, 2]) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        poly = project(corners, V, P)
        d.polygon(poly, fill=col + (70,), outline=col + (255,))
        tip = project([x, x + 0.12 * R[:, 2]], V, P)      # the hand's pointing (approach) axis
        d.line(tip, fill=col + (255,), width=4)
        lx, ly = project([x + 0.06 * R[:, 0] + 0.03 * R[:, 2]], V, P)[0]
        d.text((lx + 8, ly - 12), name, fill=col + (255,), font=fnt)
    return Image.alpha_composite(im, over)


def figure(out):
    cols = []
    for case in CASES:
        hands = build(case)
        panels = [render(hands, *v) for v in VIEWS.values()]
        title, _, _ = CASES[case]
        reached = all(hands[k]["miss"] < 0.005 for k in ("A", "B"))
        cl = hands["clear"]
        sub = (f"reached (A {hands['A']['miss']*1000:.0f} mm, B {hands['B']['miss']*1000:.0f} mm from target)" if reached
               else f"OUT OF REACH: A misses by {hands['A']['miss']*1000:.0f} mm, B by {hands['B']['miss']*1000:.0f} mm")
        sub2 = f"closest gaps: arm to arm {cl['arms']*100:.0f} cm, arm to table {cl['table']*100:.0f} cm" + (" (arm inside the table)" if cl['table'] < 0 else "")
        print(case, sub, "|", sub2, f"(parts to the other hand/part: {cl['parts']*100:.1f} cm)")
        cols.append((title, sub, sub2, panels))
        p.disconnect()
    cap, gap = 86, 8
    cl_bad = lambda t: 'inside' in t
    fig = Image.new("RGB", (3 * W + 2 * gap, cap + 2 * HPX + gap + 64), "white")
    d = ImageDraw.Draw(fig)
    big, small = font(20), font(17)
    for i, (title, sub, sub2, panels) in enumerate(cols):
        x0 = i * (W + gap)
        d.text((x0 + 10, 6), title, fill="black", font=big)
        d.text((x0 + 10, 34), sub, fill=(180, 0, 0) if sub.startswith("OUT") else (0, 120, 0), font=small)
        d.text((x0 + 10, 58), sub2, fill=(180, 0, 0) if cl_bad(sub2) else (60, 60, 60), font=small)
        for j, im in enumerate(panels):
            fig.paste(im.convert("RGB"), (x0, cap + j * (HPX + gap)))
    for j, vname in enumerate(VIEWS):
        d.rectangle([0, cap + j * (HPX + gap), 250, cap + j * (HPX + gap) + 26], fill="white")
        d.text((6, cap + j * (HPX + gap) + 3), vname, fill="black", font=small)
    d.text((10, cap + 2 * HPX + gap + 8),
           "Blue = socket hand A (left arm), orange = peg hand B (right arm). Shaded square = the hand's pad plane (drawn on top of everything);",
           fill="black", font=small)
    d.text((10, cap + 2 * HPX + gap + 32),
           "thick line = the hand's pointing axis. Dot at each commanded grasp point: green = reached, red = missed.",
           fill="black", font=small)
    fig.save(out)
    print("saved", out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--case", default="0.3", choices=list(CASES))
    a = ap.parse_args()
    if a.gui:
        hands = build(a.case, gui=True)
        p.resetDebugVisualizerCamera(1.6, -90, -30, [0.4, 0, 0.626])
        print(CASES[a.case][0], {k: f"{hands[k]['miss']*1000:.0f} mm from target" for k in ("A", "B")}, hands["clear"])
        while p.isConnected():
            time.sleep(0.05)
    else:
        figure(pathlib.Path(__file__).resolve().parents[2] / "figures" / "2026-12-03-tilt90.png")
