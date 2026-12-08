"""References for the relative controller (explainer sections 3-5).

A reference is a dict:
    p, dp, ddp, R, w, dw   the right hand's pose relative to the left hand, its velocity and acceleration (A's frame)
    pm, dpm, ddpm, RA      the placement task: midpoint of the hands (world) and the left hand's orientation (world)
    wA, dwA                optional angular velocity and acceleration of RA (world), when A turns (button move)
    center                 optional: pull the joints towards mid-range in the null space (PLANES, ALIGN, INSERT)
    K_pos, K_rot           optional 3x3 stiffness of the relative impedance (A's frame), for the insertion fixture
    imp                    optional (M, B, K): the whole relative impedance as three 6-vectors (diagonals), replacing
                           the defaults; used by checks/replication_experiment.py for Lee's Table II
Three sources fill it: hold() (START), ButtonMove (PLANES) and OperatorRef (ALIGN, INSERT).
"""
import numpy as np

from scripts.relative import exp_so3, log_so3, rot_y_rad, flip, psi_of, Y_HAT, Z_HAT
from scripts.relative_control import K_ROT

D_B = 0.3                                    # grasp-point distance after the button (m), explainer 4.3 / 7.2
PAIR_CENTRE = np.array([0.35, 0.0, 1.15])    # where the button puts the midpoint of the hands (world, m), 7.2
V_MAX, W_MAX = 0.08, 0.4                     # peak speeds of the button move (m/s, rad/s)
T_MIN = 1.0                                  # shortest button move (s)

# Operator (ALIGN, INSERT)
OP_SPEED = 0.08                              # in-plane speed at full stick (m/s), as teleop.PAD_SPEED; 0.10 until 2026-12-08
OP_TURN = 0.32                               # rotation speed about the plane normal at full stick (rad/s); 0.4 until 2026-12-08
E_MAX = 0.05                                 # the reference may lead the hand by at most this (m), as teleop.E_MAX
E_ROT = 0.2                                  # ... and by this angle about the normal (rad)
TURN_SHARE_A = 0.5                           # share of the operator's in-plane turn taken by the socket hand A (turning
                                             # the other way); 0 = A held, B turns alone (before 2026-12-05). Peg grasp
                                             # angles up to 90 deg need turns of up to 120 deg, which ran the peg arm into
                                             # a joint limit, and at tilts (-90, 90) made the elbows touch

# Insertion fixture (explainer 4.5)
ALPHA = 0.2                                  # motion across the insertion axis is scaled by this
K_ALONG, K_ACROSS = 250.0, 400.0             # stiffness along / across the insertion axis (N/m)
K_ROT_NORMAL = 5.0                           # rotational stiffness about the plane normal while inserting (N m/rad)
E_MAX_INSERT = 0.02                          # lead cap while inserting: push force <= K_ALONG * E_MAX_INSERT = 5 N


def quintic(tau):
    """s, s', s'' of s = 10 tau^3 - 15 tau^4 + 6 tau^5 (rest to rest, explainer 5.2); tau clipped to [0, 1]."""
    t = min(max(tau, 0.0), 1.0)
    return (10 * t**3 - 15 * t**4 + 6 * t**5, 30 * t**2 * (1 - t)**2, 60 * t * (1 - t) * (1 - 2 * t))


def hold(p_R, R_R, pm, RA):
    z = np.zeros(3)
    return {"p": p_R.copy(), "dp": z, "ddp": z, "R": R_R.copy(), "w": z, "dw": z,
            "pm": pm.copy(), "dpm": z, "ddpm": z, "RA": RA.copy()}


def button_target(p0, R0, d=D_B):
    """Target relative pose of the start button (explainer 5.5), in A's frame.

    1. sigma: the fingers are symmetric, so B's closing axis may end along +y or -y of A. Try both; keep the one
       whose approach axis points back at A ((R* z) . z < 0, the hands face each other), then the smaller rotation.
    2. R*: the shortest rotation taking B's closing axis b onto sigma*y (no twist about the normal).
    3. p*: B's position projected onto A's plane, scaled to the distance d; if B sits on A's normal line, along
       A's approach axis z.
    Returns p*, R*, sigma.
    """
    b = R0 @ Y_HAT
    cands = []
    for sg in (+1.0, -1.0):
        ang = float(np.arccos(np.clip(sg * Y_HAT @ b, -1.0, 1.0)))
        Rs = R0
        if ang > np.pi - 1e-2:
            # Near a half turn the shortest axis b x (sigma y) is set by numerical noise (2026-12-05 fix: in the sim it
            # once picked an axis that left the hands not facing). Flip about A's x made perpendicular to b, which is
            # the camera axis for our tilts, then finish with the small shortest rotation.
            x_perp = np.array([1.0, 0.0, 0.0]) - b[0] * b
            if np.linalg.norm(x_perp) < 1e-6:
                x_perp = Z_HAT - b[2] * b
            Rs = exp_so3(np.pi * x_perp / np.linalg.norm(x_perp)) @ Rs
        b1 = Rs @ Y_HAT
        k = np.cross(b1, sg * Y_HAT)
        s = np.linalg.norm(k)
        if s > 1e-12:
            Rs = exp_so3(k / s * np.arccos(np.clip(sg * Y_HAT @ b1, -1.0, 1.0))) @ Rs
        cands.append(((Rs @ Z_HAT) @ Z_HAT < 0, -ang, sg, Rs))
    facing, _, sigma, R_star = max(cands, key=lambda c: (c[0], c[1]))
    return in_plane_target(p0, d), R_star, sigma


def in_plane_target(p, d=D_B):
    """B's target position in A's plane (y = 0): p projected onto the plane, scaled to the distance d; if B sits on
    A's normal line, along A's approach axis z (explainer 5.5, step 3)."""
    par = p - (Y_HAT @ p) * Y_HAT
    n = np.linalg.norm(par)
    return d * (par / n if n > 0.02 * d else Z_HAT)


class ButtonMove:
    """PLANES state: quintic from the current pose to the button target (explainer 5.2-5.5), with the midpoint
    moving to PAIR_CENTRE, all on the same timing.

    Both hands turn (user's request, 2026-12-05): the relative correction R* R0^T = exp(phi) is split in half, the
    socket hand A turning by -phi/2 and the peg hand B by +phi/2 about the same world axis, so the pad planes meet in
    the middle instead of B turning all the way to A's fixed plane. The relative pose follows the same path as
    before (R0 -> R*); A's orientation reference RA0 -> RA1 = RA0 exp(-phi/2) runs in the placement task (6.1).
    B moves along a straight line relative to A in the world, and its end point is B's position seen from A's END
    frame, projected onto that plane and scaled to D_B.
    """

    def __init__(self, p0, R0, pm0, RA0, t0):
        self.p0, self.R0, self.pm0, self.RA0, self.t0 = p0, R0, pm0, RA0, t0
        _, self.R1, self.sigma = button_target(p0, R0)
        phi = log_so3(self.R1 @ R0.T)                       # relative correction in A's frame: R* = exp(phi) R0
        ang = np.linalg.norm(phi)
        cands = [phi]
        if ang > np.pi - 0.1:
            # Near a half turn either way round the axis is about as short (e.g. tilts (-90, +90): both hands point
            # up and must end facing). Keep the way that leaves B in front of A at the end (largest z in A's end frame).
            cands.append(phi - 2 * np.pi * phi / ang)
        seen = [(float((exp_so3(0.5 * ph) @ p0)[2]), i) for i, ph in enumerate(cands)]
        phi = cands[max(seen)[1]]
        self.u = 0.5 * phi                                  # each hand's share of the rotation (A frame)
        self.phi = R0.T @ phi                               # body-frame rotation vector of the relative pose, R0 -> R*
        self.RA1 = RA0 @ exp_so3(-self.u)                   # A's orientation at the end
        self.p1 = in_plane_target(exp_so3(self.u) @ p0)     # B's end position, A's end frame
        self.q1 = exp_so3(-self.u) @ self.p1                # ... the same point in A's start frame
        self.T = max(T_MIN, 15.0 / 8.0 * max(np.linalg.norm(self.q1 - p0) / V_MAX,
                                             np.linalg.norm(PAIR_CENTRE - pm0) / V_MAX,
                                             np.linalg.norm(phi) / W_MAX))

    def done(self, t):
        return t - self.t0 >= self.T

    def at(self, t):
        s, s1, s2 = quintic((t - self.t0) / self.T)
        sd, sdd = s1 / self.T, s2 / self.T ** 2
        u, dq = self.u, self.q1 - self.p0
        # B relative to A: p(s) = exp(s u) q(s), q(s) = p0 + s (q1 - p0) a straight line in A's start frame, so that
        # R_A(s) p(s) = R_A0 q(s) is straight in the world. dp/ds = u x E q + E q', d2p/ds2 = u x (u x E q) + 2 u x E q'
        E = exp_so3(s * u)
        Eq, Edq = E @ (self.p0 + s * dq), E @ dq
        dp_ds = np.cross(u, Eq) + Edq
        d2p_ds2 = np.cross(u, np.cross(u, Eq)) + 2 * np.cross(u, Edq)
        w_axis = self.R0 @ self.phi                         # = 2u: spatial (A-frame) axis of the relative rotation
        wA_axis = -self.RA0 @ u                             # world axis and share of A's rotation
        dpm = PAIR_CENTRE - self.pm0
        return {"p": Eq, "dp": sd * dp_ds, "ddp": sdd * dp_ds + sd ** 2 * d2p_ds2,
                "R": self.R0 @ exp_so3(s * self.phi), "w": sd * w_axis, "dw": sdd * w_axis,
                "pm": self.pm0 + s * dpm, "dpm": sd * dpm, "ddpm": sdd * dpm,
                "RA": self.RA0 @ exp_so3(-s * u), "wA": sd * wA_axis, "dwA": sdd * wA_axis, "center": True}


class OperatorRef:
    """ALIGN / INSERT states: the operator's 3 DOF in the plane (explainer 4.4), integrated from stick rates
    (3.2), with velocity feed-forward (3.3) and anti-windup (3.5). The robot's 3 DOF are fixed by construction:
    p_Rd = (x_op, 0, z_op) keeps B in A's plane (C2) and R_Rd = R_y(psi_op) R_0 keeps the planes parallel (C1).

    Both hands share the in-plane turn (2026-12-05, as the button move): when psi_op has changed by d since ALIGN
    began, A's orientation reference is RA1 R_y(alpha) with alpha = -TURN_SHARE_A d, so B turns by the rest. The
    sticks and (x_op, z_op) stay in frame A1 (A's frame when ALIGN began), so they don't turn with A on screen; the
    relative reference is p_Rd = R_y(alpha)^T (x_op, 0, z_op) in A's current frame, which keeps B's position relative
    to A in the world independent of the turn."""

    def __init__(self, p_star, R_star, sigma, pm, RA):
        self.sigma = sigma
        self.x, self.z = float(p_star[0]), float(p_star[2])   # frame A1
        self.psi = psi_of(R_star, sigma)                    # bumpless: start exactly at the button target
        self.psi1 = self.psi
        self.pm, self.RA1, self.RA = pm.copy(), RA.copy(), RA.copy()
        self.n = None                                       # insertion axis, frozen by the insert button (A's frame)

    def alpha(self):
        """A's turn about its own y (the plane normal) since ALIGN began (rad)."""
        return -TURN_SHARE_A * (self.psi - self.psi1)

    def start_insert(self, p_R):
        """Freeze the insertion axis n = in-plane direction from A's grasp point to B's (explainer 4.5)."""
        v = np.array([p_R[0], 0.0, p_R[2]])
        self.n = v / np.linalg.norm(v)

    def stop_insert(self):
        self.n = None

    def step(self, rates, p_R, R_R, dt):
        """rates = (vx, vz, w) in A1's in-plane axes x, z and about the normal y, at full stick = 1.
        p_R, R_R: the measured relative pose (A's current frame)."""
        v = OP_SPEED * np.array([rates[0], 0.0, rates[1]])   # frame A1
        w = OP_TURN * rates[2]
        Ra = rot_y_rad(self.alpha())                        # A's current reference frame, seen from A1
        n1 = None if self.n is None else Ra @ self.n        # insertion axis in frame A1
        if n1 is not None:                                  # fixture: damp motion across the insertion axis
            P = np.outer(n1, n1)
            v = P @ v + ALPHA * (np.eye(3) - P) @ v
            w *= ALPHA
        self.x += v[0] * dt
        self.z += v[2] * dt
        self.psi += w * dt
        # anti-windup: the reference may lead the hand by at most E_MAX in the plane and E_ROT about the normal.
        # While inserting, the lead along n is capped at E_MAX_INSERT (this caps the push force) and the lead
        # across n separately, so a sideways correction still gets through while the peg presses on the rim.
        p1 = Ra @ p_R                                       # measured relative position in frame A1
        lead = np.array([self.x - p1[0], 0.0, self.z - p1[2]])
        if n1 is None:
            parts = [(lead, E_MAX)]
        else:
            along = (lead @ n1) * n1
            parts = [(along, E_MAX_INSERT), (lead - along, E_MAX)]
        new_lead, clamped = np.zeros(3), False
        for vec, cap in parts:
            n_ = np.linalg.norm(vec)
            if n_ > cap:
                vec, clamped = vec * cap / n_, True
            new_lead += vec
        if clamped:
            self.x, self.z = p1[0] + new_lead[0], p1[2] + new_lead[2]
            v = np.zeros(3)
        psi_now = psi_of(R_R, self.sigma)
        dpsi = (self.psi - psi_now + np.pi) % (2 * np.pi) - np.pi
        if abs(dpsi) > E_ROT:
            self.psi = psi_now + np.sign(dpsi) * E_ROT
            w = 0.0
        # Back to A's current frame. alpha' = -TURN_SHARE_A w, so d/dt [R_y(alpha)^T q] = R_y(alpha)^T q' + s w y x p.
        Ra = rot_y_rad(self.alpha())
        p_ref = Ra.T @ np.array([self.x, 0.0, self.z])
        dp_ref = Ra.T @ v + TURN_SHARE_A * w * np.cross(Y_HAT, p_ref)
        self.RA = self.RA1 @ Ra
        z3 = np.zeros(3)
        ref = {"p": p_ref, "dp": dp_ref, "ddp": z3,
               "R": rot_y_rad(self.psi) @ flip(self.sigma), "w": w * Y_HAT, "dw": z3,
               "pm": self.pm, "dpm": z3, "ddpm": z3,
               "RA": self.RA, "wA": -TURN_SHARE_A * w * (self.RA1 @ Y_HAT), "dwA": z3, "center": True}
        if self.n is not None:
            P = np.outer(self.n, self.n)
            ref["K_pos"] = K_ALONG * P + K_ACROSS * (np.eye(3) - P)
            ref["K_rot"] = np.diag([K_ROT, K_ROT_NORMAL, K_ROT])
        return ref
