"""The two small camera views beside the main view, one above the other in an OpenCV window.

Changed 2026-12-08 after the first user trials (before: one fixed camera on each hand, added 2026-12-06):
- Hand camera (top): mounted beside one hand, always turned to the other hand's grasp point. On the peg hand by default:
  from there it looks into the hole, while from the socket hand the hole faces away. It sits a little behind the
  fingertips (MOUNT), so its own tool stays in view. Image up is the hand's x axis.
- Top view (bottom, replaces the second hand camera): always in the middle plane between the two hands, the plane that
  cuts the line between them in half at right angles. The camera direction is (line from socket hand to peg hand) x
  (world x). With level hands that is straight down. After the coincide button it looks straight at the common pad
  plane at every start tilt, because all tilts are about world x. Image up is world x, the socket hand is on the left
  and the peg hand on the right, as in the main view. It zooms in as the hands come together.
  It cannot show an offset along its own viewing direction (height, for level hands): use the other views for that.
- Axis lines (off by default): a line through the centre of each tool, drawn in the top view only. They give the operator
  the tools' true directions. The controller still does not know them.

The views are drawn in the display process (scripts/display.py), so they don't slow the robot down.
OpenCV, not pygame: an SDL (pygame) window would stop the pad from working whenever another window has the focus.
"""
import time

import cv2
import numpy as np
import pybullet as p

from scripts.robot import EE_LINK

WIDTH, HEIGHT = 480, 360        # pixels per camera (the image is scaled to the window)
NEAR, FAR = 0.01, 3.0           # clipping distances (m)
HAND_FOV = 55.0                 # hand camera: vertical field of view (deg)
MOUNT = (0.0, 0.15, -0.05)      # hand camera in the EE frame (m); y is mirrored on the peg hand
TOP_FOV = 30.0                  # top view: vertical field of view (deg); narrow, so little perspective distortion
TOP_MARGIN = 0.12               # top view: image width = distance between the hands + this (m) ...
TOP_WIDTH = (0.22, 0.60)        # ... within these limits (m)
TOP_CUT = 0.12                  # top view: anything more than this above the hands is cut away, so an arm can't block it (m)
FPS = 15.0                      # most frames per second
MAX_SHARE = 0.5                 # most share of the display process's time spent on these views
WINDOW = "Cameras"
SEP = 4                         # rows between the two images
ASPECT = WIDTH / (2 * HEIGHT + SEP)     # width / height of the window's image
TEXT = 0.67                     # text size in a 560 px wide window: about font size 20 (0.27 was unreadable)
AXIS_LENGTH = 0.40              # axis lines: length on each side of the tool's centre (m)
AXIS_COLORS = ((0, 110, 0), (0, 0, 190))     # socket, peg (BGR)


def ee_pose(robot):
    ls = p.getLinkState(robot, EE_LINK, computeForwardKinematics=True)
    return np.array(ls[4]), np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)


def hand_view(robot, other, side):
    """(view matrix, near clipping distance) of the camera beside `robot`'s hand, turned to the other hand;
    side = +1 (on the EE +y side) or -1."""
    pos, Rm = ee_pose(robot)
    eye = pos + Rm @ np.array([MOUNT[0], side * MOUNT[1], MOUNT[2]])
    return p.computeViewMatrix(eye.tolist(), ee_pose(other)[0].tolist(), Rm[:, 0].tolist()), NEAR


def top_view(left, right):
    """(view matrix, near clipping distance) of the camera in the middle plane between the hands."""
    a, b = ee_pose(left)[0], ee_pose(right)[0]
    line = b - a
    up = np.cross(line, [1.0, 0.0, 0.0])                     # at right angles to the line and to world x
    up = up / np.linalg.norm(up) if np.linalg.norm(up) > 1e-3 else np.array([0.0, 0.0, 1.0])
    width = np.clip(np.linalg.norm(line) + TOP_MARGIN, *TOP_WIDTH)
    dist = width / (2 * np.tan(np.radians(TOP_FOV / 2)) * WIDTH / HEIGHT)
    mid = (a + b) / 2
    return p.computeViewMatrix((mid + dist * up).tolist(), mid.tolist(), [1.0, 0.0, 0.0]), max(NEAR, dist - TOP_CUT)


def draw_axis(img, body, view, proj, color):
    """Line through the body's centre along its own z axis, clipped to what is in front of the camera."""
    pos, quat = p.getBasePositionAndOrientation(body)
    z = np.array(p.getMatrixFromQuaternion(quat)).reshape(3, 3)[:, 2]
    M = np.reshape(proj, (4, 4)).T @ np.reshape(view, (4, 4)).T
    a, b = (M @ np.append(np.array(pos) + s * AXIS_LENGTH * z, 1.0) for s in (-1, 1))
    if max(a[3], b[3]) <= NEAR:
        return
    if a[3] < NEAR:
        a = a + (b - a) * (NEAR - a[3]) / (b[3] - a[3])
    if b[3] < NEAR:
        b = b + (a - b) * (NEAR - b[3]) / (a[3] - b[3])
    h, w = img.shape[:2]
    pts = [(int(np.clip((c[0] / c[3] + 1) * w / 2, -20000, 20000)), int(np.clip((1 - c[1] / c[3]) * h / 2, -20000, 20000))) for c in (a, b)]
    cv2.line(img, *pts, color, max(1, round(w / 400)), cv2.LINE_AA)


def put_text(img, text, at, size):
    """Dark text with a light edge, readable on the table and on the floor."""
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, size, (235, 235, 235), 5, cv2.LINE_AA)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, size, (30, 30, 30), 2, cv2.LINE_AA)


class HandCameras:
    def __init__(self, robots, peg, socket, show=True, renderer=None, axis_lines=False, hand="peg"):
        """robots: {"left": socket arm, "right": peg arm}. show=False only renders (for checks and figures).
        renderer: default hardware OpenGL (needs the GUI); pass p.ER_TINY_RENDERER when headless.
        hand: which hand carries the hand camera, "socket" or "peg"."""
        left, right = robots["left"], robots["right"]
        carrier = (left, right, +1) if hand == "socket" else (right, left, -1)
        self.views = [(f"{hand} hand camera", lambda: hand_view(*carrier), HAND_FOV),
                      ("top view", lambda: top_view(left, right), TOP_FOV)]
        self.tools = (socket, peg)
        self.axis_lines = axis_lines
        self.renderer = p.ER_BULLET_HARDWARE_OPENGL if renderer is None else renderer
        self.show = show
        self.next_time, self.frames = 0.0, 0
        if show:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)       # resizable; the image scales with the window
            cv2.resizeWindow(WINDOW, WIDTH, 2 * HEIGHT + SEP)

    def grab(self, label=None, size=None):
        """Both images (BGR), hand camera on top, each with its name; label (mode and state) along the bottom.
        size = (width, height) scales them to that size first, so lines and text stay sharp."""
        w, h = size if size is not None else (WIDTH, 2 * HEIGHT + SEP)
        k = w / 560
        sep = max(1, round(SEP * k))
        heights = ((h - sep) // 2, h - sep - (h - sep) // 2)
        imgs = []
        for (name, matrix, fov), height in zip(self.views, heights):
            view, near = matrix()
            proj = p.computeProjectionMatrixFOV(fov, WIDTH / HEIGHT, near, FAR)
            rgba = p.getCameraImage(WIDTH, HEIGHT, view, proj, shadow=1, renderer=self.renderer, flags=p.ER_NO_SEGMENTATION_MASK)[2]
            img = cv2.cvtColor(np.reshape(np.asarray(rgba, dtype=np.uint8), (HEIGHT, WIDTH, 4)), cv2.COLOR_RGBA2BGR)
            if (w, height) != (WIDTH, HEIGHT):
                img = cv2.resize(img, (w, height), interpolation=cv2.INTER_LINEAR)
            if self.axis_lines and name == "top view":
                for body, color in zip(self.tools, AXIS_COLORS):
                    draw_axis(img, body, view, proj, color)
            put_text(img, name, (round(10 * k), round(24 * k)), TEXT * k)
            imgs.append(img)
        if label:
            put_text(imgs[1], label, (round(10 * k), heights[1] - round(12 * k)), TEXT * k)
        return np.vstack([imgs[0], np.full((sep, w, 3), 40, np.uint8), imgs[1]])

    def update(self, label=None):
        """Draws a new frame when one is due. Returns True if it drew one."""
        if not self.show:
            return False
        now = time.perf_counter()
        if now < self.next_time:
            return False
        if self.frames > 0 and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            self.show = False                 # the user closed the window: leave it closed, the trial goes on
            return False
        try:
            _, _, w, h = cv2.getWindowImageRect(WINDOW)      # draw at the window's size (scripts/window_layout.py
            size = (w, h) if w > 50 and h > 50 else None      # sizes it to fill the screen's height)
        except cv2.error:
            size = None
        cv2.imshow(WINDOW, self.grab(label, size))
        cv2.waitKey(1)
        self.frames += 1
        self.next_time = now + max(1.0 / FPS, (time.perf_counter() - now) / MAX_SHARE)
        return True
