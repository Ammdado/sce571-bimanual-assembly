"""The windows of a trial (main 3D view and cameras), in a process of their own (2026-12-08).

Before, physics ran inside the PyBullet window's process. Every redraw slowed the robot: trials took 1 to 4 times real
time, shared control more than full teleop, and shadows made it worse. Now the trial runs without a window and this
process only copies the joint angles and tool poses (shared memory, so the trial never waits for a redraw).
On Windows the trial also gets a processor core of its own (reserve_core). Measured on the laptop, on battery, with shadows
and cameras: 2.6 times real time without it, 0.9 with it.
"""
import ctypes
import multiprocessing as mp
import os
import sys
import time

import pybullet as p

from scripts.robot import MOVABLE

SEND_EVERY = 1 / 60       # s between copies of the state
MAIN_FPS = 30.0           # redraws of the main view per second
N = 2 * len(MOVABLE) + 14


def reserve_core(display_pid):
    """Windows only: this process gets the first core (logical processors 0 and 1), the display process the others.
    Without it PyBullet's drawing threads and Windows' power saving (this process has no window of its own) slow the
    control loop down. Returns True if it worked; if not, the trial still runs, only slower."""
    n = os.cpu_count() or 1
    if sys.platform != "win32" or not 4 <= n <= 64:
        return False
    import ctypes.wintypes as wt

    class Throttling(ctypes.Structure):                        # PROCESS_POWER_THROTTLING_STATE
        _fields_ = [("version", wt.ULONG), ("control", wt.ULONG), ("state", wt.ULONG)]

    k = ctypes.WinDLL("kernel32")
    k.OpenProcess.restype = k.GetCurrentProcess.restype = wt.HANDLE
    k.OpenProcess.argtypes = [wt.DWORD, wt.BOOL, wt.DWORD]
    k.CloseHandle.argtypes = [wt.HANDLE]
    k.SetPriorityClass.argtypes = [wt.HANDLE, wt.DWORD]
    k.SetProcessAffinityMask.argtypes = [wt.HANDLE, ctypes.c_size_t]
    me, display = k.GetCurrentProcess(), k.OpenProcess(0x0200, False, display_pid)      # PROCESS_SET_INFORMATION
    if not display:
        return False
    ok = k.SetProcessAffinityMask(display, (1 << n) - 1 - 0b11) and k.SetProcessAffinityMask(me, 0b11)
    k.CloseHandle(display)
    k.SetPriorityClass(me, 0x8000)                             # above normal
    try:
        k.SetProcessInformation.argtypes = [wt.HANDLE, ctypes.c_int, ctypes.c_void_p, wt.DWORD]
        full_speed = Throttling(1, 1, 0)
        k.SetProcessInformation(me, 4, ctypes.byref(full_speed), ctypes.sizeof(full_speed))
    except AttributeError:                                     # Windows older than 8
        pass
    return bool(ok)


def base_frame(robot):
    """Base pose as loadURDF takes it. getBasePositionAndOrientation gives the base's centre of mass instead, which is
    5 cm higher on the Panda (until this was fixed, 2026-12-08, the arms were drawn that much too high)."""
    info = p.getDynamicsInfo(robot, -1)
    return p.multiplyTransforms(*p.getBasePositionAndOrientation(robot), *p.invertTransform(info[3], info[4]))


class Display:
    def __init__(self, robots, peg, socket, cams=True, axis_lines=False, hand_cam="peg"):
        self.robots, self.tools = robots, (peg, socket)
        ctx = mp.get_context("spawn")
        self.state, self.label = ctx.Array("d", N), ctx.Array("c", 64)
        self.ready, self.stop = ctx.Event(), ctx.Event()
        self.next_time = 0.0
        self._write("")
        bases = {n: base_frame(r) for n, r in robots.items()}
        self.proc = ctx.Process(target=_run, args=(self.state, self.label, self.ready, self.stop, bases, cams, axis_lines, hand_cam), daemon=True)
        self.proc.start()
        while not self.ready.wait(0.2):                        # don't start the trial before the operator can see it
            if not self.proc.is_alive():
                raise SystemExit("The display window could not be opened.")
        self.own_core = reserve_core(self.proc.pid)

    def _write(self, label):
        q = [s[0] for n in ("left", "right") for s in p.getJointStates(self.robots[n], MOVABLE)]
        for body in self.tools:
            pos, quat = p.getBasePositionAndOrientation(body)
            q += [*pos, *quat]
        with self.state.get_lock():
            self.state[:] = q
        self.label.value = label.encode()[:63]

    def update(self, label=""):
        """Call every step. Returns False once the main window has been closed."""
        now = time.perf_counter()
        if now >= self.next_time:
            self.next_time = now + SEND_EVERY
            self._write(label)
            return self.proc.is_alive()
        return True

    def close(self):
        self.stop.set()
        self.proc.join(3)
        if self.proc.is_alive():
            self.proc.terminate()


def _run(state, label, ready, stop, bases, cams, axis_lines, hand_cam):
    """The display process."""
    from scripts.hand_cameras import HandCameras, WINDOW, ASPECT
    from scripts.scene import load_display_scene
    from scripts.window_layout import tile
    try:
        robots, peg, socket = load_display_scene(bases)
        views = HandCameras(robots, peg, socket, axis_lines=axis_lines, hand=hand_cam) if cams else None
        tile(WINDOW if cams else None, ASPECT)
        p.configureDebugVisualizer(p.COV_ENABLE_SINGLE_STEP_RENDERING, 1)      # from here on, redraw only when asked
        n, next_main = len(MOVABLE), 0.0
        while not stop.is_set() and p.isConnected():
            now = time.perf_counter()
            if now < next_main:
                time.sleep(min(0.005, next_main - now))
                continue
            next_main = now + 1 / MAIN_FPS
            with state.get_lock():
                x = state[:]
            for i, name in enumerate(("left", "right")):
                p.resetJointStatesMultiDof(robots[name], MOVABLE, [[v] for v in x[i * n:(i + 1) * n]])
            for i, body in enumerate((peg, socket)):
                k = 2 * n + 7 * i
                p.resetBasePositionAndOrientation(body, x[k:k + 3], x[k + 3:k + 7])
            p.configureDebugVisualizer(p.COV_ENABLE_SINGLE_STEP_RENDERING, 1)
            if views is not None:
                views.update(label.value.decode())
            ready.set()
    except (p.error, KeyboardInterrupt):                       # window closed, or Ctrl+C
        pass
