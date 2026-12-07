"""Relative impedance control with time-delay estimation (TDE) and an ideal velocity feedback (IVF) term,
after Lee, Chang, Jamisola 2014 (eqs. 9-11), plus the placement task of explainer 6.1.

    v_d    = xdd_Rd + M_Rd^-1 [B_Rd (xd_Rd - xd_R) + K_Rd (x_Rd - x_R) + f_R] + Gamma (xd_ideal - xd_R)
    qdd    = J_R^+ b_R + (J_2 N_R)^+ (b_2 - J_2 J_R^+ b_R) + N_12 xi,   b_R = v_d - Jdot_R qdot,  xi = -K_null qdot
    tau    = Mbar qdd + h_hat,   h_hat = tau(t - L) - Mbar(t - L) qdd(t - L),   L = one control step

x_R is the right hand's (B) pose relative to the left hand (A), in A's frame (scripts/relative.py).
Task 2 (lower priority) holds the midpoint of the two hands and A's orientation; it is our addition, not Lee's.
Deviations from Lee: rotation-matrix orientation error instead of Euler angles (explainer 2.4); a cap on the
IVF integrator lead (anti-windup); damped pseudoinverses; Mbar is recomputed at the pose where each shared-control
phase starts (constant within a phase, below), instead of once.
"""
import numpy as np
import pybullet as p

from scripts.robot import TAU_MAX, MOVABLE
from scripts.relative import (relative_pose, relative_jacobian, placement_jacobian, midpoint, rot_error, stacked_dq)

TAU_MAX14 = np.concatenate([TAU_MAX, TAU_MAX])

# Target impedance of the relative pose, in A's frame (natural frequency sqrt(K/M) = 20 rad/s, critically damped).
K_POS, K_ROT = 400.0, 20.0            # N/m, N m/rad
M_POS, M_ROT = 1.0, 0.05              # kg, kg m^2
GAMMA = 50.0                          # IVF gain, the value Lee used on every axis
IVF_CAP = (0.05, 0.3)                 # largest lead of xd_ideal over xd_R (m/s, rad/s): anti-windup, our addition
MBAR_C_MAX = 0.08                     # Mbar = c diag(M(q)) per arm, c = min(MBAR_C_MAX, MBAR_EIG / lambda_max), where
MBAR_EIG = 1.8                        # lambda_max = largest eigenvalue of M^-1 diag(M). The eigenvalues of I - M^-1 Mbar
                                      # then lie in [1 - MBAR_EIG, 1), inside the unit circle (Lee's condition), with a
                                      # 10 % margin. This Panda model's M is strongly coupled (lambda_max about 20 at the
                                      # start poses), so c is near 0.08, not 0.5 (0.5 gave a spectral radius of 9).
                                      # Mbar is computed at the pose where each shared-control phase starts (reset())
                                      # and held constant within the phase, as Lee holds it constant. Found 2026-12-05:
                                      # - Mbar fixed once at the scene's start pose: Lee's condition failed part-way
                                      #   through the (-90, +90) button move (c = 0.137, spectral radius 1.14) and the
                                      #   torques saturated.
                                      # - c too small oscillates: in a hold after full teleop the hand speed grew to
                                      #   100 mm/s with c = 0.04-0.06, 46 mm/s with 0.06-0.08, and settled at 4 mm/s
                                      #   with 0.08 on both arms. Hence the largest c the condition allows, up to 0.08.
K2_POS, D2_POS = 100.0, 20.0          # placement task, as acceleration gains (1/s^2, 1/s)
K2_ROT, D2_ROT = 100.0, 20.0
K_NULL = 5.0                          # damps the 2-DOF self-motion left after both tasks (1/s)
K_LIMIT, LIMIT_BUFFER = 50.0, 0.3     # joint-limit repulsion in the same null space (1/s^2, rad): our addition.
                                      # Without it a wrist can be driven onto its limit during the button move, and
                                      # TDE then holds a saturated torque against it (the limit balances any torque).
K_CENTER = 5.0                        # pull towards mid-range in the same null space, (1/s^2) per half-range of offset:
                                      # our addition (2026-12-05). With peg grasp angles up to 90 deg the in-plane turn
                                      # ran the peg arm's joint 5 onto its limit at some tilts; the limit repulsion
                                      # alone acts too late. Only when the reference asks for it ("center"): not in
                                      # START, so the arms don't drift while the trial starts.
DLS = 1e-3                            # damping of the pseudoinverses
Q_LO = np.tile([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973], 2)   # panda.urdf limits, both arms
Q_HI = np.tile([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973], 2)


def dpinv(J, lam=DLS):
    """Damped pseudoinverse J^T (J J^T + lam^2 I)^-1."""
    return J.T @ np.linalg.inv(J @ J.T + lam ** 2 * np.eye(J.shape[0]))


def sqrtm_psd(K):
    w, V = np.linalg.eigh(K)
    return V @ np.diag(np.sqrt(np.clip(w, 0, None))) @ V.T


def mass_matrix(robot):
    q = [p.getJointState(robot, j)[0] for j in MOVABLE]
    return np.array(p.calculateMassMatrix(robot, q))[:7, :7]


class RelativeTDE:
    """Stateful because TDE needs last step's torque and joint speed. Call observe() every step, in every
    mode, with the torque actually applied, so the estimate is ready the moment this controller takes over."""

    def __init__(self, robots, dt, mbar_eig=MBAR_EIG):
        self.dt = dt
        self.robots = (robots["left"], robots["right"])
        self.mbar_eig = mbar_eig
        self.tau_prev = None
        self.dq_prev = None
        self.Mbar_prev = None
        self.reset()

    def update_mbar(self):
        """Mbar = c diag(M(q)) for each arm at the current pose, c = min(MBAR_C_MAX, MBAR_EIG / lambda_max); also the
        scales c and Lee's spectral radius rho at this pose (< 1, since c <= MBAR_EIG / lambda_max < 2 / lambda_max).
        Called by reset(), so Mbar is constant within each phase of the shared controller."""
        blocks, scales, rhos = [], [], []
        for robot in self.robots:
            M = mass_matrix(robot)
            D = np.diag(np.diag(M))
            c = min(self.mbar_eig / float(np.linalg.eigvals(np.linalg.solve(M, D)).real.max()), MBAR_C_MAX)
            blocks.append(c * D)
            scales.append(c)
            rhos.append(float(np.abs(np.linalg.eigvals(np.eye(7) - c * np.linalg.solve(M, D))).max()))
        self.Mbar = np.block([[blocks[0], np.zeros((7, 7))], [np.zeros((7, 7)), blocks[1]]])
        self.mbar_scale, self.rho = tuple(scales), max(rhos)

    def reset(self):
        """Forget the IVF integrator and the Jacobians, and recompute Mbar at this pose: call when this controller
        (re)starts or its reference jumps."""
        self.update_mbar()
        self.v_ideal = None
        self.JR_prev = None
        self.J2_prev = None

    def observe(self, dq14, tau14):
        """Record this step's joint speeds and applied torques, and the Mbar in force (TDE needs all three: when
        reset() changes Mbar, the next estimate still uses the Mbar of the step it looks back at)."""
        self.Mbar_prev = self.Mbar
        self.dq_prev = np.array(dq14, dtype=float)
        self.tau_prev = np.array(tau14, dtype=float)

    def h_hat(self, sA, sB, dq):
        if self.tau_prev is None:                   # no history yet: fall back to the model's gravity torques
            return np.concatenate([sA["g"], sB["g"]])
        return self.tau_prev - self.Mbar_prev @ (dq - self.dq_prev) / self.dt

    def torque(self, sA, sB, ref, f_R=np.zeros(6)):
        """Joint torques (14: left arm, then right arm) for the reference `ref` (reference.py) and the
        relative contact wrench f_R (force on the peg and its moment about B's grasp point, in A's frame)."""
        dt = self.dt
        dq = stacked_dq(sA, sB)
        pR, RR = relative_pose(sA, sB)
        JR = relative_jacobian(sA, sB)
        J2 = placement_jacobian(sA, sB)
        xd = JR @ dq                                                        # [pdot_R; omega_R], A's frame
        JRdot = np.zeros_like(JR) if self.JR_prev is None else (JR - self.JR_prev) / dt
        J2dot = np.zeros_like(J2) if self.J2_prev is None else (J2 - self.J2_prev) / dt
        self.JR_prev, self.J2_prev = JR, J2

        # --- relative impedance (Lee eq. 10) ---
        if "imp" in ref:        # a full diagonal impedance (M, B, K), 6 values each, e.g. Lee's Table II
            Mdiag, Bdiag, Kdiag = (np.asarray(v, dtype=float) for v in ref["imp"])   # (checks/replication_experiment.py)
            K, Bd, Minv = np.diag(Kdiag), np.diag(Bdiag), np.diag(1.0 / Mdiag)
        else:                   # teleoperation: M_POS, M_ROT and critical damping for the stiffness given
            Kp = ref.get("K_pos", K_POS * np.eye(3))
            Ko = ref.get("K_rot", K_ROT * np.eye(3))
            K = np.block([[Kp, np.zeros((3, 3))], [np.zeros((3, 3)), Ko]])
            Bd = 2.0 * np.block([[np.sqrt(M_POS) * sqrtm_psd(Kp), np.zeros((3, 3))],
                                 [np.zeros((3, 3)), np.sqrt(M_ROT) * sqrtm_psd(Ko)]])
            Minv = np.diag([1 / M_POS] * 3 + [1 / M_ROT] * 3)
        e = np.concatenate([ref["p"] - pR, rot_error(ref["R"], RR)])
        xd_d = np.concatenate([ref["dp"], ref["w"]])
        xdd_d = np.concatenate([ref["ddp"], ref["dw"]])
        a_target = xdd_d + Minv @ (Bd @ (xd_d - xd) + K @ e + f_R)
        if self.v_ideal is None:
            self.v_ideal = xd.copy()
        lead = self.v_ideal - xd                                            # anti-windup: cap the integrator's lead
        for sl, cap in ((slice(0, 3), IVF_CAP[0]), (slice(3, 6), IVF_CAP[1])):
            n = np.linalg.norm(lead[sl])
            if n > cap:
                lead[sl] *= cap / n
        v_d = a_target + GAMMA * lead
        self.v_ideal = xd + lead + a_target * dt
        b_R = v_d - JRdot @ dq

        # --- placement task (explainer 6.1): midpoint and A's orientation, world frame ---
        sp, sR = 0.5 * (sA["twist"][:3] + sB["twist"][:3]), sA["twist"][3:]
        a2 = np.concatenate([
            ref["ddpm"] + K2_POS * (ref["pm"] - midpoint(sA, sB)) + D2_POS * (ref["dpm"] - sp),
            ref.get("dwA", 0.0) + K2_ROT * rot_error(ref["RA"], sA["R"]) + D2_ROT * (ref.get("wA", 0.0) - sR)])
        b_2 = a2 - J2dot @ dq

        # --- prioritized accelerations ---
        I = np.eye(14)
        JRp = dpinv(JR)
        NR = I - JRp @ JR
        qdd_R = JRp @ b_R
        qdd = qdd_R + dpinv(J2 @ NR) @ (b_2 - J2 @ qdd_R)
        J12 = np.vstack([JR, J2])
        q = np.concatenate([sA["q"], sB["q"]])
        push = np.clip(LIMIT_BUFFER - (q - Q_LO), 0, None) - np.clip(LIMIT_BUFFER - (Q_HI - q), 0, None)
        xi = -K_NULL * dq + K_LIMIT * push
        if ref.get("center", False):
            xi += K_CENTER * (0.5 * (Q_LO + Q_HI) - q) / (0.5 * (Q_HI - Q_LO))
        qdd += (I - dpinv(J12) @ J12) @ xi

        tau = self.Mbar @ qdd + self.h_hat(sA, sB, dq)
        return np.clip(tau, -TAU_MAX14, TAU_MAX14)
