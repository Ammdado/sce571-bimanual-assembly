# Replication statement (Phase 4)

Section text for report v3. Every number below comes from our runs of 2026-12-06 (`data/replication/summary.csv`) or from the paper's PDF (checked the same day). Numbers marked "read from a figure" are approximate.

**Paper.** J. Lee, P. H. Chang and R. S. Jamisola, "Relative impedance control for dual-arm robots performing asymmetric bimanual tasks," *IEEE Trans. Industrial Electronics*, 61(7), 2014.

## What we replicated

We implemented the paper's controller on two simulated Franka Panda arms in PyBullet, at 1 kHz. It is relative impedance control with time-delay estimation (TDE) and ideal velocity feedback (IVF), their eqs. 9–11. Both arms are treated as one manipulator through the relative Jacobian, and only the pose of the peg hand relative to the socket hand is controlled.

We then repeated the paper's impedance test in our scene. In the paper, the tool robot writes "JOY" on a plate held by the reference robot. In our test, the socket hand holds the "plate", which is the socket floor, and the peg hand presses the end of the peg on it.

**Same as the paper:**
- the three impedance sets of their Table II. All have $M = 10$. Along the plate normal $Z_R$, $B$ = 620, 700, 760 and $K$ = 600, 500, 400 N/m (damping ratios 4, 5, 6). On the other five axes, $B = 200$ and $K = 1000$;
- IVF gain $\Gamma = 50$;
- quintic reference segments;
- five contact phases, so ten contact and non-contact transitions.

**Test.**
- Each run starts like a shared-control trial. After the coincide button, the scripted operator lines the peg up over the hole.
- Then the script takes over with a fixed reference, about 94 s long. It repeats this cycle five times:
  1. lower the peg into the socket;
  2. press 1 cm past the floor and hold 5 s;
  3. lift out;
  4. move around a 3 cm square without contact.
- We ran each set at four arm configurations, from the start tilts (0°, 0°), (−45°, 90°), (−90°, −45°) and (45°, 90°). That makes 12 runs.
- Six more runs, at tilts (45°, −45°) and (90°, −90°), ended in the same arm posture as (0°, 0°) and gave the same numbers, so we count them once.

## Results

Table 1. Lee et al. (hardware) against our simulation (range over the four configurations).

| Measure | Lee et al. 2014 | Ours |
|---|---|---|
| Realized stiffness along $Z_R$, sets 1 / 2 / 3 (N/m) | 595.62 / 505.10 / 405.4 (0.73 / 1.02 / 1.35 % off) | 600.00 / 500.00 / 400.00 (all within 0.002 N/m) |
| Steady contact force, sets 1 / 2 / 3 (N) | about 13 for set 1 (read from Fig. 12) | 5.99 / 4.99 / 4.00 |
| rms impedance error along $Z_R$ over the whole test, sets 1 / 2 / 3 (N) | 0.397 / 0.419 / 0.441 | 0.28–0.30 / 0.31–0.34 / 0.31–0.36 |
| rms impedance error in steady contact (N) | not reported | 0.01–0.03 |
| Peak impedance error, at impacts (N) | about 4–5 (read from Figs. 11, 14) | 17–26 |
| Peak contact force, at impacts (N) | about 30 for set 1 (read from Fig. 12) | 9.8–12.0 |
| rms tracking error $X_R$ / $Y_R$ / $Z_R$, set 1 (mm) | 0.9 / 0.1 / 16.0 | 0.04–0.06 / 0.01–0.05 / 5.9 |
| Largest rms rotation error, set 1 (deg) | 0.0034 | 0.0043 |

The impedance error is the deviation from the target behaviour, $\sigma = M\ddot e + B\dot e + K e + f_R$ along $Z_R$, where $e$ is the reference minus the actual relative pose and $f_R$ the contact force on the peg. Figures: `docs/figures/replication-run.png` (the whole test at tilts (0°, 0°), in the layout of Lee's Figs. 13–15) and `docs/figures/replication-cycle.png` (one contact cycle).

## What was reproduced

1. **The target impedance in steady contact.** At every set and configuration, the contact force settled at $K_d$ times the distance between the reference and the hand: 6, 5 and 4 N for a 10 mm offset. In the steady windows (the last 3 s of each hold), the force's standard deviation was at most 0.011 N.
2. **The effect of the damping ratio.** Lee et al. report that a smaller damping ratio gives a faster settling and a smaller overshoot. We see the same order after each lift-off at tilts (0°, 0°):
   - the peg went past its reference by 1.67, 2.66 and 3.76 mm for damping ratios 4, 5 and 6;
   - 2 s after the reference stopped, it was still 0.22, 0.61 and 1.27 mm away.
3. **The size of the impedance error.** The rms over the whole test is of the same order as Lee's. It rises from set 1 to set 3 at every configuration, as in their results, and its peaks come at the impacts, as in their Figs. 11 and 14.
4. **Stable contact transitions.** No run lost a grasp. That is 180 transitions in 18 runs. The peg moved at most 0.1 mm in its hand, and the socket at most 0.6 mm. Lee's condition on the TDE gain held: the eigenvalues of $I - M^{-1}\bar M$ had magnitude at most 0.973.
5. **Tracking of quintic relative trajectories.** Out of contact, at speeds up to about 6 cm/s, the largest in-plane error was 0.031 mm and the largest rotation error 0.016° (100 Hz samples). The coincide-button tests add 25 more start poses (planes coincident within 0.01 mm and 0.01°).

## What differs from the paper, and why

1. **The stiffness matches exactly, and this is expected.** In simulation, $f_R$ is the exact contact force, the same signal the controller uses. With the IVF integrator, the only state where the arms can rest is the one where $K e + f_R = 0$. The exact match therefore checks our signs, frames and the TDE/IVF steady state. It cannot show the errors of a real force sensor and plate, which our setup does not have. Lee's 0.7–1.4 % should not be read as something we beat.
2. **Lower forces.** Our reference goes 1 cm past the surface, against about 2 cm in the paper (read from their Fig. 13). The simulated grasp holds only 10 N per axis.
3. **A slower approach.** On a rigid surface the force at impact is about $B$ times the approach speed, and $B$ is 620–760 here.
   - Our first version reached the floor at 35 mm/s. The force peaked at 12.8 N and the peg moved 4.1 mm in the hand.
   - The final version reaches the floor at about 9 mm/s.
   - Impact peaks remain. They are what dominates the rms impedance error.
4. **Larger impedance-error peaks.** We compute $\ddot e$ by differencing the relative velocity at 1 ms, without filtering, on rigid contact. Lee et al. do not say how they obtained $\ddot e$. Their plate was acrylic, while our contact is between rigid bodies.
5. **No writing in contact.** Inside the socket the peg has only 2 mm of play, and friction would hold it, so our in-plane moves are made out of contact. Our $X_R$ and $Y_R$ tracking errors come from free motion. Lee's come from writing on the plate, so they are not comparable.
6. **The $Z_R$ tracking error** is large by design in both tests, because the reference goes past the surface. Ours is smaller because our offset is smaller and we spend less of the test in contact.
7. **Robot and implementation.** These are listed in our adaptation table:
   - two 7-DOF Pandas instead of two 6-DOF arms, with a placement task and joint-limit terms in the extra null space;
   - $L$ = 1 ms instead of 2 ms;
   - $\bar M$ = $c\,\mathrm{diag}(M(q))$, with $c$ set from Lee's condition instead of by trial and error;
   - a rotation-matrix orientation error instead of Euler angles;
   - $f_R$ from the simulator's contact points instead of a wrist sensor.
8. **Two points in the paper.**
   - Eq. 17 prints $(M\ddot e + B\dot e + Ke) - f_R$. Read together with eq. 6, this would equal $2|f_R|$ in steady contact. Their Fig. 11 (about 0.4 N against a 13 N force) shows they measured the deviation from eq. 6, so we computed that.
   - Table II gives $B$ = 700 for set 2, while the legends of Figs. 13–15 say 710. We used Table II.

## What we did not test

- The writing task itself.
- Sensor noise and filtering.
- Delays.
- Model errors other than those PyBullet has.
- Changes of $\bar M$ or $\Gamma$.

We have not re-derived the paper's stability proof (its appendix).

## Where the evidence is

- **Experiment:** `checks/replication_experiment.py`. Run it from the repo folder with `python checks/replication_experiment.py --sets 1 2 3 --tilts 0 0`. The script's header explains every choice.
- **Data:** `data/replication/`:
  - `summary.csv` has one row per run;
  - `set<k>_t<tilts>.csv` has a 100 Hz trace per run;
  - `run_all.sh` and `run_more.sh` are the commands used.
- **Figures:** `checks/plot_replication.py`. It needs matplotlib, which is not in the course environment.
- **The one controller change:** `scripts/relative_control.py` accepts a full diagonal impedance ($M$, $B$, $K$) in the reference, so Lee's Table II can be used. The teleoperation settings are unchanged.
