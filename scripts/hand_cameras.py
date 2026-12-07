"""Eye-in-hand cameras: one on each hand, shown one above the other in an OpenCV window (added 2026-12-06, user's
request; stacked instead of side by side the same day, also on request: the socket hand's camera on top).

Each camera is fixed to its hand's EE frame (panda_grasptarget, between the fingertips) and moves with the hand:
- It sits MOUNT_Y out along the finger-closing axis y, level with the fingertips (a bracket at the side of the
  hand, just past its edge). Being off the pad plane, it is never blocked by its own part: a grasp angle turns
  the part about y, inside the plane.
- It looks at the point AIM_Z out along the hand's approach axis z, so it sees the common plane from the side:
  its own part at one edge, the other part coming in. Mount and field of view were picked 2026-12-06 from
  rendered views (checks/hand_camera_check.py): closer to the plane the camera's own finger filled a third of the
  image; with a narrower view, a peg held at 60 deg put the socket outside the peg camera's frame.
- The socket hand's camera is on its +y side and the peg hand's on its -y side. After the coincide button the
  hands face each other with opposite y axes, so both cameras look from the same side of the common plane.
- Image up is the hand's x axis. In ALIGN the left stick then moves the peg up/down and left/right in the socket
  camera's image (and the socket the opposite way in the peg camera's image).

Rendering costs wall time, so a frame is drawn at most FPS times a second, and less often if rendering would take
more than MAX_SHARE of the wall time (the trial loop runs in real time and only sleeps while it is ahead).
The window is sized by scripts/window_layout.py to the screen's full height, and each frame is scaled up to the
window (the cameras still render 320 x 240 each; rendering more pixels costs more time, see below).
Measured in the GUI on 2026-12-06 (scripted 12.9 s trial, shadows off): a pair of 320 x 240 images takes about 28 ms,
so about 7 frames a second; the trial took 39.4 s of wall time with the cameras and 25.7 s without (37.2 s with
400 x 300 images at about 5 frames a second). A 10 % share gave 35.9 s at under 3 frames a second, so 20 % stays.
The course's vision scripts show their cameras the same way (cv2.imshow + waitKey). OpenCV, not pygame: an
SDL (pygame) window would stop the pad from working whenever another window has the focus.
"""
import time

import cv2
import numpy as np
import pybullet as p

from scripts.robot import EE_LINK

WIDTH, HEIGHT = 320, 240        # pixels per camera (the window can be enlarged; the image scales)
FOV = 80.0                      # vertical field of view (deg)
NEAR, FAR = 0.01, 3.0           # clipping distances (m)
MOUNT_Y = 0.14                  # camera offset beside the finger pads, along EE y (m)
MOUNT_Z = 0.0                   # and along EE z: level with the fingertips (m)
AIM_Z = 0.10                    # aim point on the hand's approach axis (m)
FPS = 15.0                      # most frames per second
MAX_SHARE = 0.2                 # most share of wall time spent rendering
WINDOW = "Hand cameras"
SEP = 4                         # rows between the two images
ASPECT = WIDTH / (2 * HEIGHT + SEP)     # width / height of the window's image


def _text(img, text, org, scale, color):
    """Text with a white outline, readable on any background."""
    thick = max(1, round(scale / 0.6))
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), thick + 1, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def hand_view(robot, side):
    """View matrix of the camera on `robot`'s hand; side = +1 (on the hand's +y side) or -1."""
    ls = p.getLinkState(robot, EE_LINK, computeForwardKinematics=True)
    pos, Rm = np.array(ls[4]), np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
    eye = pos + Rm @ np.array([0.0, side * MOUNT_Y, MOUNT_Z])
    target = pos + Rm @ np.array([0.0, 0.0, AIM_Z])
    return p.computeViewMatrix(eye.tolist(), target.tolist(), Rm[:, 0].tolist())


class HandCameras:
    def __init__(self, robots, show=True, renderer=None):
        """robots: {"left": socket arm, "right": peg arm}. show=False only renders (for checks and figures).
        renderer: default hardware OpenGL (needs the GUI); pass p.ER_TINY_RENDERER when headless."""
        self.cams = [("socket hand (left)", robots["left"], +1), ("peg hand (right)", robots["right"], -1)]
        self.proj = p.computeProjectionMatrixFOV(FOV, WIDTH / HEIGHT, NEAR, FAR)
        self.renderer = p.ER_BULLET_HARDWARE_OPENGL if renderer is None else renderer
        self.show = show
        self.next_time, self.frames, self.render_time = 0.0, 0, 0.0
        if show:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)       # resizable; the image scales with the window
            cv2.resizeWindow(WINDOW, WIDTH, 2 * HEIGHT + SEP)

    def grab(self, label=None, size=None):
        """Both camera images, socket hand on top, peg hand below (BGR), each with its name; label (mode and state)
        along the bottom. size = (width, height) scales the pair to that size first, so the text stays sharp."""
        imgs = []
        for name, robot, side in self.cams:
            _, _, rgba, _, _ = p.getCameraImage(WIDTH, HEIGHT, hand_view(robot, side), self.proj,
                                                renderer=self.renderer, flags=p.ER_NO_SEGMENTATION_MASK)
            imgs.append(cv2.cvtColor(np.reshape(np.asarray(rgba, dtype=np.uint8), (HEIGHT, WIDTH, 4)), cv2.COLOR_RGBA2BGR))
        frame = np.vstack([imgs[0], np.full((SEP, WIDTH, 3), 40, np.uint8), imgs[1]])
        if size is not None and tuple(size) != (frame.shape[1], frame.shape[0]):
            frame = cv2.resize(frame, tuple(size), interpolation=cv2.INTER_LINEAR)
        k = frame.shape[1] / WIDTH                            # text scale
        lower = round(frame.shape[0] * (HEIGHT + SEP) / (2 * HEIGHT + SEP))       # top of the peg image
        for (name, _, _), top in zip(self.cams, (0, lower)):
            _text(frame, name, (round(8 * k), top + round(22 * k)), 0.6 * k, (40, 40, 40))
        if label:
            _text(frame, label, (round(8 * k), frame.shape[0] - round(10 * k)), 0.5 * k, (90, 30, 30))
        return frame

    def update(self, label=None):
        """Call once per control step: draws a new frame when one is due. Returns True if it drew one."""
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
            size = (w, h) if w > 0 and h > 0 else None        # sizes it to fill the screen's height)
        except cv2.error:
            size = None
        cv2.imshow(WINDOW, self.grab(label, size))
        cv2.waitKey(1)
        spent = time.perf_counter() - now
        self.frames += 1
        self.render_time += spent
        self.next_time = now + max(1.0 / FPS, spent / MAX_SHARE)
        return True

    def close(self):
        if self.frames:
            print(f"hand cameras: {self.frames} frames, {1000 * self.render_time / self.frames:.1f} ms each on average")
        try:
            cv2.destroyWindow(WINDOW)
        except cv2.error:
            pass
