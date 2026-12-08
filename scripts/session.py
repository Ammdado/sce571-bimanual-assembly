"""One teleoperation session: two controllers, switched live with the Options ("start") button.

shared  Lee's relative impedance controller (TDE + IVF, scripts/relative_control.py) with shared control
        (explainer 7.1): START (hold) -> coincide button -> PLANES (button move) -> ALIGN (operator's 3 in-plane
        DOF) <-> insert button <-> INSERT (fixture along the frozen insertion axis).
full    per-arm Cartesian impedance (scripts/controllers.py, the baseline); the pad drives all 12 DOF, L2 / R2 turn
        the left / right hand instead of moving it. The coincide and insert buttons do nothing here.

Switching is bumpless: the new controller starts from the hands' current poses, and the TDE history is kept up
to date in both modes. Call step() once per physics step, then p.stepSimulation().
"""
import numpy as np
import pybullet as p

from scripts import teleop
from scripts.contact import contact_wrench
from scripts.controllers import impedance_torque
from scripts.reference import hold, ButtonMove, OperatorRef, PAIR_CENTRE
from scripts.relative import relative_pose, midpoint
from scripts.relative_control import RelativeTDE
from scripts.robot import read_state, tool_gravity, ARM

SHARED, FULL = "shared", "full"
START, PLANES, ALIGN, INSERT = "START", "PLANES", "ALIGN", "INSERT"


class Session:
    def __init__(self, robots, tools, dt, mode=SHARED, verbose=True, lock_mode=False):
        self.robots, self.tools, self.dt, self.verbose = robots, tools, dt, verbose
        self.peg = p.getConstraintInfo(tools["right"])[2]
        self.socket = p.getConstraintInfo(tools["left"])[2]
        self.tde = RelativeTDE(robots, dt)
        self.edges = teleop.ButtonEdges()
        self.t = 0.0
        self.mode = mode
        self.lock_mode = lock_mode                     # user study: Options does nothing, one controller per run
        self.state = START
        self.switches = 0
        self.ignored_presses = 0                       # coincide / insert presses made in full teleop
        self.time_in = {}
        self.events = []
        self.peak_rumble_force = 0.0
        s = self.states()
        self.targets = {n: [s[n]["x"].copy(), s[n]["R"].copy()] for n in ("left", "right")}
        self.ref = self.move = self.op = None
        if mode == SHARED:
            self._enter_start(s)

    # ---------- helpers ----------
    def states(self):
        return {n: read_state(r) for n, r in self.robots.items()}

    def label(self):
        return "FULL TELEOP (per-arm impedance)" if self.mode == FULL else f"SHARED (relative, Lee): {self.state}"

    def state_now(self):
        return FULL if self.mode == FULL else self.state

    def _event(self, text):
        self.events.append((round(self.t, 3), text))
        if self.verbose:
            print(f"[{self.t:7.2f} s] {text}")

    def _per_arm(self, s):
        """Per-arm impedance towards self.targets, with the held part's weight compensated."""
        return np.concatenate([impedance_torque(s[n], *self.targets[n], g_tool=tool_gravity(s[n], self.tools.get(n)))
                               for n in ("left", "right")])

    def _apply(self, s, tau14):
        p.setJointMotorControlArray(self.robots["left"], ARM, p.TORQUE_CONTROL, forces=tau14[:7].tolist())
        p.setJointMotorControlArray(self.robots["right"], ARM, p.TORQUE_CONTROL, forces=tau14[7:].tolist())
        self.last_tau = tau14
        self.tde.observe(np.concatenate([s["left"]["dq"], s["right"]["dq"]]), tau14)

    # ---------- states ----------
    def _enter_start(self, s):
        sA, sB = s["left"], s["right"]
        pR, RR = relative_pose(sA, sB)
        self.ref = hold(pR, RR, midpoint(sA, sB), sA["R"])
        self.state, self.move, self.op = START, None, None
        self.tde.reset()

    def _enter_full(self, s):
        self.targets = {n: [s[n]["x"].copy(), s[n]["R"].copy()] for n in ("left", "right")}

    def _start_planes(self, s):
        sA, sB = s["left"], s["right"]
        pR, RR = relative_pose(sA, sB)
        RA_hold = self.op.RA if self.op is not None else self.ref["RA"]
        self.move = ButtonMove(pR, RR, midpoint(sA, sB), RA_hold, self.t)
        self.state = PLANES
        self.tde.reset()
        self._event(f"coincide: button move of {self.move.T:.2f} s (sigma {self.move.sigma:+.0f})")

    def settle(self, seconds):
        """Hold the start poses with per-arm impedance (as run_trial.py does) before the trial clock starts."""
        for _ in range(int(seconds / self.dt)):
            s = self.states()
            self._apply(s, self._per_arm(s))
            p.stepSimulation()
        s = self.states()
        if self.mode == SHARED:
            self._enter_start(s)

    # ---------- one control step ----------
    def step(self, axes, buttons):
        """Read the pad, run the active controller, apply the torques. Returns the force used for rumble (N)."""
        s = self.states()
        sA, sB = s["left"], s["right"]
        pressed = self.edges.update(buttons) if buttons is not None else set()

        if teleop.BTN_OPTIONS in pressed and not self.lock_mode:
            self.switches += 1
            if self.mode == SHARED:
                self.mode = FULL
                self._enter_full(s)
            else:
                self.mode = SHARED
                self._enter_start(s)
            self._event(f"switched to {self.label()}")
        if self.mode == SHARED:
            if teleop.BTN_COINCIDE in pressed and self.state in (START, ALIGN):
                self._start_planes(s)
            elif teleop.BTN_INSERT in pressed and self.state == ALIGN:
                self.op.start_insert(relative_pose(sA, sB)[0])
                self.state = INSERT
                self._event("insert: axis frozen")
            elif teleop.BTN_INSERT in pressed and self.state == INSERT:
                self.op.stop_insert()
                self.state = ALIGN
                self._event("insert off: back to ALIGN")
        elif pressed & {teleop.BTN_COINCIDE, teleop.BTN_INSERT}:
            self.ignored_presses += 1
            self._event("coincide / insert ignored in full teleop")

        f, m = contact_wrench(self.peg, self.socket, sB["x"])
        if self.mode == FULL:
            if axes is not None:
                rates = teleop.full_rates(axes, buttons)
                for n in ("left", "right"):
                    self.targets[n] = teleop.update_pose_target(self.targets[n], s[n], *rates[n])
            tau = self._per_arm(s)
            rumble = float(np.linalg.norm(f))
        else:
            pR, RR = relative_pose(sA, sB)
            if self.state == PLANES:
                ref = self.move.at(self.t)
                if self.move.done(self.t):
                    self.op = OperatorRef(self.move.p1, self.move.R1, self.move.sigma, PAIR_CENTRE, self.move.RA1)
                    self.state = ALIGN
                    self._event("planes coincide: ALIGN (operator has the in-plane DOF)")
            elif self.state in (ALIGN, INSERT):
                rates = teleop.shared_rates(axes) if axes is not None else np.zeros(3)
                ref = self.op.step(rates, pR, RR, self.dt)
            else:
                ref = self.ref
            f_R = np.concatenate([sA["R"].T @ f, sA["R"].T @ m])
            tau = self.tde.torque(sA, sB, ref, f_R)
            if self.state == INSERT:
                n = self.op.n
            else:
                v = np.array([pR[0], 0.0, pR[2]])
                n = v / max(np.linalg.norm(v), 1e-9)
            rumble = abs(float(f_R[:3] @ n))
            self.ref_now = ref
        self._apply(s, tau)
        self.peak_rumble_force = max(self.peak_rumble_force, rumble)
        key = FULL if self.mode == FULL else self.state
        self.time_in[key] = self.time_in.get(key, 0.0) + self.dt
        self.t += self.dt
        return rumble

    def summary_fields(self):
        order = (START, PLANES, ALIGN, INSERT, FULL)
        return {**{f"time_{k}_s": round(self.time_in.get(k, 0.0), 2) for k in order},
                "switches": self.switches, "peak_rumble_force_N": round(self.peak_rumble_force, 1)}
