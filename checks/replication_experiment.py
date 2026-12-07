"""Replication experiment: Lee, Chang and Jamisola 2014's relative impedance test (their Sec. III, Table II,
eq. 17, Table III) on our two Pandas, with the socket floor as the plate and the peg as the pen.

    pixi run python checks/replication_experiment.py                         # sets 1-3 at tilts (0, 0)
    pixi run python checks/replication_experiment.py --sets 1 --tilts 45 -45

What Lee et al. did: the tool robot wrote "JOY" on a plate held by the reference robot (5 contact phases, 10
contact / non-contact transitions, quintic segments). The relative impedance was compliant and overdamped along
the plate normal Z_R (Table II: M = 10, B = 620 / 700 / 760, K = 600 / 500 / 400 N/m, damping ratio 4 / 5 / 6
for sets 1-3) and stiff, critically damped on the other five axes (M = 10, B = 200, K = 1000). They report the
realized stiffness along Z_R in steady contact, the rms of the impedance error norm along Z_R (eq. 17) and the
rms tracking errors (Table III), with Gamma = 50 and L = 2 ms.

Here the socket hand A holds the plate (the socket's floor; its normal is A's z) and the peg hand B the pen (the
peg's end face). Same Table II impedance and Gamma, Lee's law as implemented (scripts/relative_control.py, 1 kHz).
1. A shared trial starts as usual (scripts/scripted_pad.py "shared": coincide button, the scripted operator lines
   the peg up over the hole). When it presses insert, this script takes over with its own reference.
2. Reference in A's frame, all segments quintic, rest to rest; the peg held straight (grasp angles 0):
   tip 7 cm above the floor; then 5 cycles of: down into the socket (tip 5 mm above the floor, 2 s), slowly on to
   1 cm past the floor (3 s; it reaches the floor at about 9 mm/s), hold 5 s, back out to 7 cm (2 s), wait 2 s,
   a 3 cm square in A's x-y plane (4 x 1 s, no contact).
Differences from Lee, by necessity:
- The reference goes 1 cm past the surface, not about 2 cm (their Fig. 13), so the steady force (about 6 N at
  600 N/m, against their 13 N) stays below the grasp limit (10 N per axis, released above 12 N for 20 ms).
- The in-plane moves are made out of contact: inside the socket the peg has 2 mm of play, and friction holds it.
- The peg reaches the floor slowly. On a rigid surface the force at impact is about B v (B = 620-760 here): a first
  version reached the floor at 35 mm/s, the contact force peaked at 12.8 N and the peg moved 4.1 mm in the hand
  (the grasp constraint holds 10 N). Lee's impact peaks, about 30 N against 13 N steady (their Fig. 12), are of
  the same kind.
- Steady-state windows: the last 3 s of each 5 s hold (Lee's were read off their plots).

Measures (Z_R = A's z; f = contact force on the peg, A's frame; e = x_d - x_R):
- realized stiffness K_real = mean(f_z) / mean(-e_z) in each steady window, and the least-squares slope over all;
- impedance error along Z_R, sigma_z = M e''_z + B e'_z + K e_z + f_z, i.e. the deviation from Lee's eq. 6
  (-f = M e'' + B e' + K e, the sign convention of our law). Lee's eq. 17 prints a minus before f_R, which
  read literally with eq. 6 would give 2|f| in steady contact; their Fig. 11 (about 0.4 N against 13 N) shows
  they measured the deviation. e'' uses the relative acceleration by finite difference of J_R qdot (1 ms);
- rms tracking errors per axis over the whole reference (Table III), position in mm, rotation error vector in deg
  (Lee used Euler angle errors);
- peak contact force, peak grasp-constraint force and the slip of each part in its hand.
Writes one summary row per run (--summary) and a 100 Hz trace per run (--traces: tip height above the floor,
actual and reference, i.e. z_R and z_Rd - 90 mm; errors; f_z; sigma_z and its largest |value| in each 10 ms); plot with
checks/plot_replication.py (needs matplotlib, which the course environment does not have).
"""
import argparse
import csv
import os
import sys
import time

import numpy as np
import pybullet as p

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from scripts.contact import relative_wrench
from scripts.metrics import TrialMetrics
from scripts.reference import quintic
from scripts.relative import relative_pose, relative_jacobian, stacked_dq, rot_error, exp_so3, log_so3, rot_y_rad, flip
from scripts.robot import force_magnitude
from scripts.scene import build_scene, DT, BOX_SIZE, PEG_OFFSET
from scripts.scripted_pad import ScriptedPad
from scripts.session import Session, INSERT

# Lee 2014, Table II: (M, B, K) diagonals, axes X, Y, Z, then the three rotations; Z_R is the constrained axis
LEE_SETS = {
    1: ([10.0] * 6, [200, 200, 620, 200, 200, 200], [1000, 1000, 600, 1000, 1000, 1000], 4),
    2: ([10.0] * 6, [200, 200, 700, 200, 200, 200], [1000, 1000, 500, 1000, 1000, 1000], 5),
    3: ([10.0] * 6, [200, 200, 760, 200, 200, 200], [1000, 1000, 400, 1000, 1000, 1000], 6),
}
LEE_RESULTS = {1: (595.62, 0.397), 2: (505.10, 0.419), 3: (405.4, 0.441)}   # realized K (N/m), rms |sigma| (N)

Z_TOUCH = PEG_OFFSET + BOX_SIZE[2]       # B's grasp point above the socket floor when the peg tip touches it (0.09 m)
Z_OUT = Z_TOUCH + 0.07                   # tip 7 cm above the floor, 3 cm above the rim
Z_NEAR = Z_TOUCH + 0.005                 # tip 5 mm above the floor, inside the socket
DEPTH = 0.01                             # the reference goes this far past the floor
Z_PRESS = Z_TOUCH - DEPTH
SQUARE = 0.03                            # side of the in-plane square (m)
HOLD, SS = 5.0, 3.0                      # contact hold, and its last SS seconds are the steady-state window (s)
CYCLES = 5
GRASP_BREAK, GRASP_HOLD = 12.0, 0.020    # the grasp rule of run_teleop.py
TRACE_EVERY = 10                         # trace rows every 10 steps (100 Hz)
# data/ sits next to this folder's parent in the team repo, and one level higher in the local project (code/ inside it)
CODE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.isdir(os.path.join(CODE, "data"))
DATA = os.path.normpath(os.path.join(CODE, "" if REPO else "..", "data", "replication"))


def segments(p0, R0, R_al):
    """(duration s, end position, end rotation, tag) from the takeover pose; tag 'ss' marks the steady windows."""
    segs = [(3.0, np.array([0.0, 0.0, Z_OUT]), R_al, "out"), (1.0, None, None, "out")]
    for k in range(CYCLES):
        sg = 1.0 if k % 2 == 0 else -1.0          # alternate the square's direction
        segs += [(2.0, np.array([0.0, 0.0, Z_NEAR]), R_al, "down"),
                 (3.0, np.array([0.0, 0.0, Z_PRESS]), R_al, "press"),     # reaches the floor at about 9 mm/s
                 (HOLD - SS, None, None, "hold"), (SS, None, None, f"ss{k + 1}"),
                 (2.0, np.array([0.0, 0.0, Z_OUT]), R_al, "up"), (2.0, None, None, "out")]
        for c in ((SQUARE, 0), (SQUARE, SQUARE), (0, SQUARE), (0, 0)):
            segs.append((1.0, np.array([sg * c[0], sg * c[1], Z_OUT]), R_al, "square"))
    return segs


class Reference:
    """Piecewise quintic reference through the segments (positions on straight lines, rotations on geodesics)."""

    def __init__(self, p0, R0, segs, t0):
        self.items, t, pa, Ra = [], t0, p0, R0
        for T, pb, Rb, tag in segs:
            pb = pa if pb is None else pb
            Rb = Ra if Rb is None else Rb
            self.items.append((t, T, pa, Ra, pb - pa, log_so3(Ra.T @ Rb), tag))
            t, pa, Ra = t + T, pb, Rb
        self.t_end = t

    def at(self, t):
        for t0, T, pa, Ra, dp, phi, tag in self.items:
            if t < t0 + T or (t0, T) == self.items[-1][:2]:
                s, s1, s2 = quintic((t - t0) / T)
                sd, sdd = s1 / T, s2 / T ** 2
                w = Ra @ phi                                      # rotation axis in A's frame
                return {"p": pa + s * dp, "dp": sd * dp, "ddp": sdd * dp,
                        "R": Ra @ exp_so3(s * phi), "w": sd * w, "dw": sdd * w}, tag
        raise ValueError


def run(set_id, tilts, seed_time=40.0, verbose=True):
    Md, Bd, Kd, zeta = (np.array(v, dtype=float) if i < 3 else v for i, v in enumerate(LEE_SETS[set_id]))
    robots, tools = build_scene(False, tilts=tilts)
    ses = Session(robots, tools, DT, verbose=False)
    ses.settle(1.0)
    metrics = TrialMetrics(tools)
    pad = ScriptedPad("shared", ses)
    # 1. the trial's start, until the scripted operator presses insert
    while ses.state != INSERT:
        axes, buttons = pad.read()
        ses.step(axes, buttons)
        p.stepSimulation()
        metrics.step(DT, True)
        if ses.t > seed_time:
            p.disconnect()
            return None, f"never reached INSERT in {seed_time:.0f} s"
    # 2. Lee's experiment from here
    s = ses.states()
    sA, sB = s["left"], s["right"]
    p0, R0 = relative_pose(sA, sB)
    sigma = ses.op.sigma
    R_al = rot_y_rad(np.pi if sigma > 0 else 0.0) @ flip(sigma)  # peg axis = -A's z, closing axes parallel
    ref = Reference(p0, R0, segments(p0, R0, R_al), ses.t)
    place = {"pm": ses.op.pm.copy(), "dpm": np.zeros(3), "ddpm": np.zeros(3), "RA": ses.op.RA.copy(),
             "wA": np.zeros(3), "dwA": np.zeros(3), "center": True, "imp": (Md, Bd, Kd)}
    ses.tde.reset()                                          # bumpless start, Mbar at this pose
    rho_start = ses.tde.rho
    tde = ses.tde
    t_start = ses.t
    n = int(round((ref.t_end - t_start) / DT))
    rec = {k: np.zeros((n, 6)) for k in ("e", "de", "dd_d", "f", "xd")}
    rec["z"] = np.zeros((n, 2))                              # z_R and z_Rd (A's frame)
    rec["tag"] = [""] * n
    rec["t"] = np.zeros(n)
    over = {k: 0 for k in tools}
    peak_grasp, outcome, wall0 = 0.0, "done", time.time()
    for i in range(n):
        s = ses.states()
        sA, sB = s["left"], s["right"]
        r, tag = ref.at(ses.t)
        r.update(place)
        pR, RR = relative_pose(sA, sB)
        xd = relative_jacobian(sA, sB) @ stacked_dq(sA, sB)
        f_R = relative_wrench(ses.peg, ses.socket, sA, sB)
        tau = tde.torque(sA, sB, r, f_R)
        ses._apply(s, tau)
        rec["t"][i] = ses.t - t_start
        rec["e"][i] = np.concatenate([r["p"] - pR, rot_error(r["R"], RR)])
        rec["de"][i] = np.concatenate([r["dp"], r["w"]]) - xd
        rec["dd_d"][i] = np.concatenate([r["ddp"], r["dw"]])
        rec["xd"][i] = xd
        rec["f"][i] = f_R
        rec["tag"][i] = tag
        rec["z"][i] = (pR[2], r["p"][2])
        p.stepSimulation()
        ses.t += DT
        metrics.step(DT, True)
        for name, c in tools.items():
            fg = force_magnitude(c)
            peak_grasp = max(peak_grasp, fg)
            over[name] = over[name] + 1 if fg > GRASP_BREAK else 0
        if max(over.values()) >= int(round(GRASP_HOLD / DT)):
            outcome = f"grasp lost at t = {rec['t'][i]:.2f} s"
            n = i + 1
            break
    # contact pose: Lee's condition with the Mbar in force (it was set at the takeover pose)
    from scripts.relative_control import mass_matrix
    rho_contact = max(float(np.abs(np.linalg.eigvals(np.eye(7) - np.linalg.solve(mass_matrix(rb), tde.Mbar[k:k + 7, k:k + 7]))).max())
                      for k, rb in ((0, robots["left"]), (7, robots["right"])))
    drift = metrics.summary("x", "x", 0.0)
    p.disconnect()

    t = rec["t"][:n]
    e, de, f = rec["e"][:n], rec["de"][:n], rec["f"][:n]
    xdd = np.vstack([np.zeros((1, 6)), np.diff(rec["xd"][:n], axis=0) / DT])     # relative acceleration, backward diff.
    dde = rec["dd_d"][:n] - xdd
    sig = Md[2] * dde[:, 2] + Bd[2] * de[:, 2] + Kd[2] * e[:, 2] + f[:, 2]       # deviation from eq. 6 along Z_R
    tags = rec["tag"][:n]
    win = [np.array([tg == f"ss{k}" for tg in tags]) for k in range(1, CYCLES + 1)]
    k_win = [float(np.mean(f[w, 2]) / np.mean(-e[w, 2])) for w in win if w.any()]
    ss = np.any(win, axis=0)
    k_ls = float(np.sum(f[ss, 2] * -e[ss, 2]) / np.sum(e[ss, 2] ** 2))
    contact = np.abs(f[:, 2]) > 1e-6
    row = {
        "set": set_id, "K_d_N_per_m": Kd[2], "B_d": Bd[2], "zeta": zeta, "tilt_left": tilts[0], "tilt_right": tilts[1],
        "outcome": outcome, "K_real_N_per_m": round(k_ls, 3), "K_error_pct": round(100 * (k_ls - Kd[2]) / Kd[2], 4),
        "K_window_min": round(min(k_win), 3), "K_window_max": round(max(k_win), 3),
        "f_ss_mean_N": round(float(np.mean(f[ss, 2])), 3), "f_ss_std_N": round(float(np.std(f[ss, 2])), 4),
        "e_ss_mean_mm": round(1000 * float(np.mean(e[ss, 2])), 3),
        "sigma_rms_N": round(float(np.sqrt(np.mean(sig ** 2))), 3),
        "sigma_rms_ss_N": round(float(np.sqrt(np.mean(sig[ss] ** 2))), 4),
        "sigma_peak_N": round(float(np.max(np.abs(sig))), 1),
        **{f"rms_{a}_mm": round(1000 * float(np.sqrt(np.mean(e[:, i] ** 2))), 3) for i, a in enumerate("XYZ")},
        **{f"rms_rot_{a}_deg": round(float(np.degrees(np.sqrt(np.mean(e[:, 3 + i] ** 2)))), 4) for i, a in enumerate("xyz")},
        "peak_contact_N": round(float(np.max(np.linalg.norm(f[:, :3], axis=1))), 1),
        "contact_s": round(float(np.sum(contact) * DT), 2),
        "peak_grasp_N": round(peak_grasp, 1), "peg_drift_mm": drift["peg_drift_mm"], "socket_drift_mm": drift["socket_drift_mm"],
        "rho_start": round(rho_start, 3), "rho_contact": round(rho_contact, 3),
        "duration_s": round(float(t[-1]), 1), "wall_s": round(time.time() - wall0, 1),
    }
    blk = np.abs(sig[: (n // TRACE_EVERY) * TRACE_EVERY]).reshape(-1, TRACE_EVERY).max(axis=1)
    return (row, (t, e, f, sig, tags, blk, rec["z"][:n])), None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sets", type=int, nargs="+", default=[1, 2, 3], choices=[1, 2, 3])
    ap.add_argument("--tilts", type=float, nargs=2, default=[0.0, 0.0])
    ap.add_argument("--summary", default=os.path.join(DATA, "summary.csv"), help="CSV the summary rows are appended to")
    ap.add_argument("--traces", default=DATA, help="folder for the 100 Hz traces ('' = none)")
    args = ap.parse_args()
    for sid in args.sets:
        res, err = run(sid, args.tilts)
        if err:
            print(f"set {sid}, tilts {args.tilts}: {err}")
            continue
        row, (t, e, f, sig, tags, blk, z) = res
        print(", ".join(f"{k} {v}" for k, v in row.items()))
        os.makedirs(os.path.dirname(os.path.abspath(args.summary)), exist_ok=True)
        new = not os.path.exists(args.summary)
        with open(args.summary, "a", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)
        if args.traces:
            os.makedirs(args.traces, exist_ok=True)
            name = os.path.join(args.traces, f"set{sid}_t{args.tilts[0]:+.0f}{args.tilts[1]:+.0f}.csv")
            m = len(blk)
            with open(name, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["t_s", "phase", "tip_mm", "tip_d_mm", "e_x_mm", "e_y_mm", "e_z_mm", "e_rx_deg", "e_ry_deg", "e_rz_deg",
                            "f_z_N", "sigma_z_N", "abs_sigma_z_max_N"])
                for j in range(m):
                    i = j * TRACE_EVERY
                    w.writerow([f"{t[i]:.3f}", tags[i], *(f"{1000 * (v - Z_TOUCH):.4f}" for v in z[i]),
                                *(f"{1000 * v:.4f}" for v in e[i, :3]),
                                *(f"{np.degrees(v):.5f}" for v in e[i, 3:]), f"{f[i, 2]:.4f}", f"{sig[i]:.4f}",
                                f"{blk[j]:.4f}"])
            print(f"  trace: {name}")


if __name__ == "__main__":
    main()
