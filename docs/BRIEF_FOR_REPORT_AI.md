# SCE571 Group 4, scenario 6: project brief for writing the reports and the presentation

Last updated 2026-12-08. Team repo: `Ammdado/sce571-bimanual-assembly` (private). File paths below are relative to the repo root.

This brief covers the whole project:
- the course requirements;
- the paper we replicate;
- the simulation and the controller;
- what went wrong on the way and how we fixed it;
- the results we have so far, and what is still missing.

Use it to write report v3 (Phase 4), report v4 (Phase 5) and the final presentation. The derivations behind the controller are in `docs/shared-control-explainer.md`. Its sections are cited below as "explainer N".

---

## 0. Rules for using this brief

1. **Use only facts from this brief and the repo.** Every number here comes from a simulation run, the code or the paper, and runs are dated. If the report needs a number that isn't here (for example a user-study result), leave a visible gap such as `[TODO: run X]` and say which run would produce it. Never estimate or round up a missing result.
2. **Never invent a citation.** The verified references are in `docs/references.bib` (32 entries, the Phase 2 report's list). Cite only those, or new ones the team gives you with a DOI.
3. **A scripted operator is not a person.** Most Phase 4 results come from `scripts/scripted_pad.py`, a fake gamepad whose "operator" reads the true peg and socket poses from the simulator. Those trials test the controller and the state machine. They say nothing about how hard the task is for a human.
4. **Section 9 lists what is not done.** Do not write any of it as done.
5. **Keep claim and evidence apart.** Say what Lee et al. claim, and separately what we reproduced and with which evidence (Section 3.4).
6. **The team's report style:**
   - short and plain, in the team voice ("we"), numbers with units, no promotional words;
   - name every change from Lee's method and say why;
   - learning-based work (AlphaNIST, Wrede et al. 2024, SIMPLe / Franzese et al. 2024) is related work, described neutrally. The team's internal comparison of the four candidate papers stays out of the report.
   - Past reports: Phase 2 was 6 pages (HTML + MathJax printed to PDF), Phase 3 one page. The team's working rule is that a numbered quantity must be checked against its source before it is written.
7. **Team name.** "New Group 4" on Blackboard. The Phase 2 report and the team roadmap still say "Team 3".

---

## 1. The course and what is graded

SCE571 Robot Dynamics and Control, KFUPM, first semester 2026/2027, instructor Dr. Ramy Rashad. The course asks each team to reproduce a published teleoperation control architecture on the provided PyBullet Franka simulation, driven by a PS5 DualSense controller, then evaluate it with controlled experiments and a user study. We use a PS4 DualShock 4, which the course's gamepad code also reads, and the same rumble interface.

| Phase | Deliverable | Course week | Weight | Our status (2026-12-08) |
|---|---|---|---|---|
| 1 | Team and scenario selection | 5 | 0% | done: scenario 6 |
| 2 | Report v1: literature review | 7 | 5% | revised report sent to the instructor on 3 Nov 2026 (`reports/SCE571_Phase2_Report_Scenario6.pdf`) |
| 3 | Report v2: scenario, baseline, pilot | 9 | 5% | package built 7 Nov (`reports/SCE571_Group4_Phase3_Report.pdf`). The repo README (7 Nov) says it was submitted, but the project notes still list the upload as open: confirm with the team |
| 4 | Report v3: controller design and validation | 13 | 10% | controller implemented and tested 5–6 Dec; replication experiment and statement done 6 Dec; report not written |
| 5 | Report v4 + presentation: user study | 17 | 5% | study run on 8 Dec with 14 participants (Section 7.6); questionnaire answers not in the repo; report not written |

**Bonus (2.5%).** For work that "extends the literature-based project in a meaningful and testable way", for example by introducing shared autonomy. It "must be clearly distinguished from the reproduced method and supported by an experiment against the replication and baseline."

**Phase 4 deliverables** (course brief):
- controller source code integrated with the PyBullet framework;
- a technical description of the architecture: equations or pseudocode, parameters, gains, signal mappings;
- the DualSense mapping: motion commands, gripper commands, clutch or mode switching, vibration or trigger feedback;
- a replication statement: which results or behaviours of the paper were reproduced, with the evidence;
- a quantitative comparison with the Phase 3 baseline under matched conditions (plots, tables, task metrics), over more than one initial condition;
- a robustness or ablation experiment (changed initial conditions, disturbance, parameter variation, feedback removal or assistance removal);
- a short demo video, with a representative failure where appropriate.

The brief also says: if the paper reports numbers, explain meaningful differences rather than claiming exact reproduction without evidence.

**Phase 5 deliverables:**
- **Design:** one focused study question, hypotheses, conditions, participant instructions and the protocol. Within-subject where feasible: standardized instructions, practice trials, repeated trials per condition, counterbalanced order. The task, camera view, robot limits and logging must be the same in every condition.
- **Data:** anonymized trial logs and a data dictionary.
- **Analysis:** objective measures (success rate, completion time, collisions, peak force, drops) and subjective measures from an approved questionnaire (NASA-TLX is in our bib: Hart and Staveland 1988).
- **Results:** reported with their uncertainty, interpretation, limitations and recommendations.
- **Presentation:** in the last class.

**Scenario 6 (course list, as recorded in our direction memo).**
- **Task:** one arm supports a socket while the other inserts a mating part. Start with simple peg-and-socket geometry.
- **Control challenge:** relative-pose control, compliant coordination, distributing motion or compliance between the arms.
- **Haptics:** insertion-force cues, and warnings when the supporting arm moves too much or loses its grasp.
- **User study:** fixed vs compliant supporting arm with the same operator interface.
- **Measures:** assembly success, insertion force, alignment time, supporting-object displacement.

---

## 2. The project in one paragraph

Two simulated Franka Panda arms stand side by side at a table. The left hand holds a square socket and the right hand a square peg, and an operator with a gamepad must insert the peg.

- **Replication:** the relative impedance controller of Lee, Chang and Jamisola (2014). It treats the two arms as one redundant manipulator through the relative Jacobian and controls only the pose of one hand relative to the other, using time-delay estimation (TDE) and ideal velocity feedback (IVF).
- **Our extension, a shared-control layer on top:**
  - one button makes the robot bring the two hands' finger-pad planes together, so they coincide;
  - the operator then controls only the 3 in-plane DOF (2 translations, 1 rotation) while the robot holds the other 3;
  - a second button freezes the insertion axis and caps the push force.
- **Baseline:** the Phase 3 controller, per-arm Cartesian impedance, with the operator driving all 12 DOF ("full teleop").

The Options button switches between the two controllers at any time. Each trial starts with both hands tilted at random. Optionally the parts are also held crooked in the fingers, so that only the operator knows the in-plane angles.

---

## 3. The primary paper

J. Lee, P. H. Chang and R. S. Jamisola, "Relative Impedance Control for Dual-Arm Robots Performing Asymmetric Bimanual Tasks", *IEEE Transactions on Industrial Electronics*, vol. 61, no. 7, pp. 3786–3796, July 2014, DOI 10.1109/TIE.2013.2266079. The PDF is in the team's project folder, not in this repo (copyright): ask the team for it before quoting equation or figure numbers.

### 3.1 What it proposes
- **One manipulator.** The task variable is the pose $x_R$ of the tool robot's end effector relative to the reference robot's, with $\dot x_R = J_R\dot q$, where $J_R$ is the relative Jacobian.
- **The law (Lee eqs. 9–11, as written in explainer G1):**

$$
\tau_u = \bar M J_R^{+}\left(v_d - \dot J_R \dot q\right) + \hat h, \qquad \hat h = \tau_u(t-L) - \bar M \ddot q(t-L)
$$

$$
v_d = \underbrace{\ddot x_{Rd} + M_{Rd}^{-1}\left[B_{Rd}(\dot x_{Rd}-\dot x_R) + K_{Rd}(x_{Rd}-x_R) + f_R\right]}_{a_{\text{target}}} + \Gamma\left(\dot x_{R,\text{ideal}} - \dot x_R\right), \qquad \dot x_{R,\text{ideal}} = \int a_{\text{target}}\,dt
$$

  - $M_{Rd}, B_{Rd}, K_{Rd}$ is the desired relative impedance and $f_R$ the relative contact force.
  - TDE estimates all the unknown dynamics (gravity, Coriolis, friction, contact) from the previous step's torque and acceleration. The only model it needs is a constant diagonal $\bar M$.
  - IVF, the $\Gamma$ term, makes up for the TDE error.
  - $L$ is the sampling period.
- **Condition on $\bar M$:** the TDE error stays bounded if the eigenvalues of $I - M^{-1}\bar M$ lie inside the unit circle (Lee Sec. III-C and appendix, as summarized in explainer 8.5).

### 3.2 How Lee et al. validated it
Taken from the paper; Tables II and III and the result numbers were checked against the PDF on 2026-12-06.
- **Hardware:** two 6-DOF industrial robots (Faraman-AC2 and Faraman-AT2), an ATI Gamma force/torque sensor on the reference robot, sampling period 2 ms.
- **Task:** the tool robot writes "JOY" on a plate held by the reference robot, which involves contact, non-contact and the transitions between them. The relative trajectory has 27 segments, each a fifth-order polynomial.
- **Impedance (Table II):** $M_{Rd} = 10\,I_6$ in all three sets. Along the plate normal $Z_R$: $B = 620, 700, 760$ and $K = 600, 500, 400$ N/m for sets 1, 2, 3 (damping ratios 4, 5, 6: compliant and overdamped). The other five axes: $B = 200$, $K = 1000$ (critically damped, stiff). The legends of their Figs. 13–15 give $B = 710$ for set 2, against 700 in Table II.
- **Results:**
  - realized relative stiffness along $Z_R$ in steady contact (windows $t$ = 8–10, 16–22, 30–40, 48–52, 58–60 s): 595.62 N/m against 600 (0.73%), 505.10 against 500 (1.02%), 405.4 against 400 (1.35%);
  - rms of the relative impedance error norm along $Z_R$ (their eq. 17): 0.397, 0.419 and 0.441 N for sets 1, 2, 3, with peaks of about 4–5 N at each impact (Figs. 11, 14);
  - contact force along $Z_R$ about 13 N steady for set 1, with peaks near 30 N at each impact (Fig. 12);
  - rms tracking errors (Table III, set 1): $X_R$ 0.9 mm, $Y_R$ 0.1 mm, $Z_R$ 16.0 mm; $\alpha_R$ 0.0015°, $\beta_R$ 0.0034°, $\gamma_R$ 0.0007°. The large $Z_R$ error is by design: the reference goes past the plate to keep contact;
  - $\Gamma = 50$ on every axis.

### 3.3 Mapping the paper onto our setup

| Lee 2014 | This project |
|---|---|
| reference robot A (holds the plate) | left Panda, holds the socket (A) |
| tool robot B (writes) | right Panda, holds the peg (B) |
| two 6-DOF arms: 12 joints, 6 redundant | two 7-DOF Pandas: 14 joints, 8 redundant |
| wrist force/torque sensor for $f_R$ | $f_R$ summed from PyBullet's contact points |
| sampling period $L$ = 2 ms | $L$ = 1 ms (1 kHz physics and control) |
| Euler angles in $x_R$ | rotation-matrix orientation error |
| pre-planned writing trajectory | operator's stick rates integrated into $x_{Rd}$, plus one quintic move for the button |
| no null-space task ($\xi = 0$) | lower-priority placement task, plus damping, joint-limit and mid-range terms in the remaining null space |

### 3.4 Replication status: what we can and cannot claim today
- **Shown (evidence in Section 7):**
  - Lee's control structure runs on two Pandas in PyBullet at 1 kHz;
  - it is stable in holding, in tracking a relative reference and in contact;
  - it tracks the button move's relative reference closely: the planes coincide within 0.01° and 0.01 mm at all 25 start pairs;
  - it completes insertions driven by the scripted operator.
- **Measured on 2026-12-06 (the replication experiment, Section 7.5):** Lee's impedance test, repeated in our scene with their Table II settings:
  - the realized stiffness;
  - the impedance error along $Z_R$;
  - the rms tracking errors;
  - the effect of the damping ratio.

  The replication statement is written: `docs/REPLICATION_STATEMENT.md`. Use its claims and its caveats as they are. In particular, the exact stiffness match is expected in simulation and must not be presented as beating Lee's 0.7–1.35 %.

---

## 4. The scenario in simulation

- **Scene** (`scripts/scene.py`): the course table, top at about $z$ = 0.626 m. Two Pandas stand on its back edge at $y = \pm 0.3$ m, both facing $+x$. Torque control on all arm joints; physics and control step 1 ms.
- **Parts:**
  - Peg: 20 × 20 × 100 mm, 0.1 kg, in the right hand, its centre 40 mm out from the grasp point.
  - Socket: a 24 mm square hole (2 mm clearance on each side of the peg), 40 mm deep, 2 mm walls, 0.3 kg, in the left hand.
- **Grasps:** a fixed constraint between hand and part, with `maxForce` = 10 N (PyBullet applies it per force axis).
  - A grasp counts as lost when the constraint force exceeds 12 N for 20 ms. At first contact, Bullet produces a 1–3 ms spike of 13–16 N while the part moves less than 0.1 mm.
  - The Phase 3 pilot used a single step over 12 N, so "grasp lost" means different things in the two phases. `--grasp-rule instant` restores the old rule.
- **End effector:** `panda_grasptarget`, the point between the fingertips. The fingers close along EE $y$, so a held part's axis lies in the EE $x$–$z$ plane (the "pad plane"), whose normal is EE $y$.
- **Start conditions** (`run_teleop.py`):
  - each hand is tilted about world $x$ (the camera axis). All 25 pairs of −90, −45, 0, 45, 90° were tested; since 2026-12-08 random cases use −45, 0, 45 (never both 0), and `--hard` uses the full set;
  - optionally a grasp angle about EE $y$ (`--grasp-angle random`, on by default in study runs): socket −15..15° and peg −30..30°, in 15° steps (with `--hard`: 30° and 60°). The controller never reads it; only the operator can see it;
  - both arms settle for 1 s before the clock starts.
- **Success:** the peg tip is inside the hole and at least 30 mm below the rim, with both grasps still attached, within the time limit (120 s in `run_teleop.py`; the Phase 3 pilot used 60 s).
- **Failure:** a lost grasp, or the time limit.
- **Other endings:** Ctrl+C is logged as "stopped" and closing the window as "ended early". To reset, run the script again: it rebuilds the same scene.
- **What the operator sees:**
  - the PyBullet window, from behind the robots looking down: distance 1.0 m, yaw −90°, pitch −53.2°, target (0.40, 0, 0.77);
  - a second window with the peg hand's camera and a top view (Section 5.9).

---

## 5. Controller architecture

### 5.1 Block diagram

```mermaid
flowchart LR
  OP[Operator] -->|sticks, buttons| PAD[DualShock 4 / DualSense]
  PAD -->|Options| MODE{mode}
  MODE -->|shared| SM[State machine: START, PLANES, ALIGN, INSERT]
  SM --> REF[Relative reference: hold / quintic button move / integrated stick rates / insertion fixture]
  REF -->|x_Rd and its rates, midpoint, A orientation| LEE[Lee 2014 relative impedance, TDE + IVF, with placement task]
  MODE -->|full| TGT[Per-hand pose targets, 12 DOF, L2/R2 = rotate]
  TGT --> IMP[Per-arm Cartesian impedance + gravity compensation]
  LEE -->|torques, 14 joints| SIM[PyBullet: two Pandas, peg, socket, 1 kHz]
  IMP -->|torques, 14 joints| SIM
  SIM -->|q, qdot| LEE
  SIM -->|q, qdot| IMP
  SIM -->|contact points to f_R| LEE
  SIM -->|contact force| RUM[Rumble]
  RUM --> PAD
  SIM -->|main view + peg hand camera + top view| OP
```

Both controllers record the joint speeds and applied torques at every step, so TDE has a valid history when the operator switches to shared mode.

### 5.2 Relative kinematics (`scripts/relative.py`; explainer 2)
A is the socket hand (left) and B the peg hand (right). Everything is expressed in A's frame:

$$
p_R = R_A^\top (p_B - p_A), \qquad R_R = R_A^\top R_B,
$$

$$
J_R = \begin{bmatrix} R_A^\top & 0 \\ 0 & R_A^\top \end{bmatrix}
\begin{bmatrix} -J_{vA} + [r]_\times J_{\omega A} & J_{vB} \\ -J_{\omega A} & J_{\omega B} \end{bmatrix}, \qquad r = p_B - p_A .
$$

- $\dot J_R$ is taken by finite difference over one step.
- `checks/relative_check.py` compares $J_R$ against central differences of the pose: relative error about $10^{-5}$.
- Orientation error (explainer 2.4): $e_R = \tfrac12(R_{Rd}^\top R_R - R_R^\top R_{Rd})^\vee$. The orientation rows of $x_{Rd} - x_R$ are $-R_R\,e_R$.

### 5.3 Lee's law as implemented (`scripts/relative_control.py`)

$$
v_d = \ddot x_{Rd} + M_{Rd}^{-1}\left[B_{Rd}(\dot x_{Rd} - \dot x_R) + K_{Rd}(x_{Rd} - x_R) + f_R\right] + \Gamma(\dot x_{\text{ideal}} - \dot x_R)
$$

$$
\ddot q_{des} = J_R^{+} b_R + (J_2 N_R)^{+}\left(b_2 - J_2 J_R^{+} b_R\right) + N_{12}\,\xi, \qquad b_R = v_d - \dot J_R \dot q, \quad N_R = I - J_R^+J_R
$$

$$
\tau = \bar M \ddot q_{des} + \hat h, \qquad \hat h = \tau(t-L) - \bar M(t-L)\,\frac{\dot q(t) - \dot q(t-L)}{L}, \qquad L = 1\ \text{ms}
$$

- **Applied torque.** $\tau$ is clipped to the Panda's limits (87 N m on joints 1–4, 12 N m on joints 5–7), and the clipped torque is the one stored for the next $\hat h$.
- **Task 2, lower priority (our addition, explainer 6.1):** $J_2 = [J_m;\ J_{oA}]$.
  - The midpoint of the two grasp points tracks a target: $J_m = \tfrac12[J_{vA}\ \ J_{vB}]$.
  - The socket hand's orientation tracks a reference: $J_{oA} = [J_{\omega A}\ \ 0]$.
  - $b_2$ is a PD law with feedforward: 100 s⁻² and 20 s⁻¹, for both position and orientation.
- **Remaining null space** ($14 - 12 = 2$ DOF; $N_{12}$ projects onto it), our additions:
  - $\xi = -K_N\dot q$ with $K_N$ = 5 s⁻¹ damps the elbows' self-motion;
  - joint-limit repulsion: 50 s⁻² per rad, within 0.3 rad of a limit;
  - in PLANES, ALIGN and INSERT only, a weak pull towards mid-range, $K_C (q_{mid} - q)/q_{half}$ with $K_C$ = 5 s⁻²;
  - damped pseudoinverses (damping $10^{-3}$).
- **IVF:** $\Gamma = 50$, Lee's value. The lead of $\dot x_{\text{ideal}}$ over $\dot x_R$ is capped at 0.05 m/s and 0.3 rad/s (anti-windup, our addition).
- **$\bar M$:**
  - **Rule:** per arm, $\bar M = c\,\mathrm{diag}(M(q))$ with $c = \min(0.08,\ 1.8/\lambda_{\max})$, where $\lambda_{\max}$ is the largest eigenvalue of $M^{-1}\mathrm{diag}(M)$. This keeps Lee's condition with a 10% margin; the spectral radius of $I - M^{-1}\bar M$ comes out at about 0.97.
  - **Why near 0.08:** this Panda model's mass matrix is strongly coupled ($\lambda_{\max} \approx 20$ at the start poses). $c$ = 0.5 gave a spectral radius of 9.2 and the arms went unstable. Too small also failed: in a hold after full teleop, the hand speed grew to 100 mm/s with $c$ = 0.04–0.06 and to 46 mm/s with 0.06–0.08, and settled at 4 mm/s with 0.08.
  - **When it is computed:** at the pose where each shared phase starts (entering START, also from full teleop, and at each coincide press), then held constant within the phase. Lee computes it once. Computed once at the scene's start, it broke Lee's condition part-way through the (−90°, +90°) button move: spectral radius 1.14 at $t$ = 4.5 s, with saturated torques (explainer 10.2–10.3).
- **Relative impedance:** $K$ = 400 N/m and 20 N m/rad, $M$ = 1 kg and 0.05 kg m², critically damped (natural frequency 20 rad/s).

### 5.4 Contact wrench $f_R$ (`scripts/contact.py`; explainer 10.1, 10.7)
- **What is summed:** every peg–socket contact point from `getContactPoints`, normal force plus the two friction forces. With the peg as body A in that call, the friction terms enter with a minus sign.
- **Moment point:** B's grasp point. $f_R$ pairs with the relative twist, so its power is $f\cdot\dot p_R + m\cdot\omega_R$, and $\dot p_R$ is the velocity of B's grasp point. The whiteboard design had said A's grasp point; this was corrected.
- **Frame:** A's frame.
- **Check:** `checks/contact_check.py` presses a free peg sideways in a fixed socket. At rest, the summed contact force balances gravity and the push, and the moment about the peg's centre of mass is about zero.

### 5.5 The shared-control layer (our extension; explainer 4, 5, 7, 10)
**Who controls what: the split follows the information.**
- **The robot knows** both hand poses, and so both pad-plane normals. **It does not know** how each part sits in its fingers.
- **The robot holds 3 DOF:** the two relative tilts of the pad planes and their offset along the normal, (C1) $c_A \times c_B = 0$ and (C2) $c_A\cdot(p_B - p_A) = 0$. Neither needs the part angles.
- **The operator commands the other 3 DOF:** two in-plane translations and the rotation about the common normal. These depend on what only the operator can see.
- **Built into the reference by construction:** $p_{Rd} = (x_{op}, 0, z_{op})$ and $R_{Rd} = R_y(\psi_{op})R_0$, with $R_0 = R_x(\pi)$. The operator cannot command a tilt or a plane offset, even by accident.

**State machine** (`scripts/session.py`):

| State | Entered by | Reference | Operator | Robot |
|---|---|---|---|---|
| START | trial start, or switching from full teleop | hold the current pose | — | holds |
| PLANES | Square (coincide) in START or ALIGN | quintic move to the button target | locked out | makes the planes coincide, 0.3 m apart, pair centred at (0.35, 0, 1.15) m |
| ALIGN | automatically, when the move ends | integrated stick rates | lines the peg up in the plane | holds C1 and C2 |
| INSERT | Circle in ALIGN (Circle again goes back) | stick along the frozen axis $n$; motion across it scaled down | pushes in | holds C1, C2 and the fixture |

**Button move (PLANES)** (`ButtonMove` and `button_target` in `scripts/reference.py`):
- **Target:**
  - B's closing axis is turned onto A's (either sign), keeping the candidate whose approach axis points back at A;
  - B goes onto A's plane, 0.3 m from A;
  - the midpoint of the pair goes to (0.35, 0, 1.15) m in the world;
  - near a half turn, an explicit flip about A's $x$ comes first, then a small shortest rotation (explainer 5.5, 10.6).
- **The planes meet in the middle:** A turns by $-\phi/2$ and B by $+\phi/2$ about one world axis, and B moves on a straight line relative to A (explainer 10.11).
- **Timing:** quintic $s = 10\tau^3 - 15\tau^4 + 6\tau^5$ (rest to rest, no force jump). Duration $T = \tfrac{15}{8}\max(\text{distances}/v_{\max},\ \text{angle}/\omega_{\max})$ with $v_{\max}$ = 0.08 m/s and $\omega_{\max}$ = 0.4 rad/s, at least 1 s; measured 3.5–14.7 s over the 25 tilt pairs.
- **Hand-over:** the operator's integrators start from the target, so the switch to ALIGN is bumpless.
- **Where 0.3 m and (0.35, 0, 1.15) m come from:** a reach search over centres and distances at every tilt (explainer 7.2). 0.3 m is reachable at every tilt with at least 8 cm table clearance and 10 cm between the arms; 0.8 m fails at 90°.

**Operator reference (ALIGN):**
- **Left stick:** in-plane translation of B relative to A, up to 0.08 m/s (0.10 until 2026-12-08). Up/down is along A's $x$, left/right along A's approach axis $z$. The axes are taken as they were when ALIGN began (frame A1), so they stay fixed on screen.
- **Right stick up/down:** rotation about the plane normal, up to 0.32 rad/s (0.4 until 2026-12-08). The turn is shared: B turns half and A turns half the other way (`TURN_SHARE_A` = 0.5). This keeps the forearms inside their joint ranges at 90° turns (explainer 10.13).
- **Reference:** velocity feedforward is included, and the reference may lead the hand by at most 5 cm and 0.2 rad (anti-windup).

**Insertion fixture (INSERT, explainer 4.5, 10.9):**
- **Axis:** $n = (p_B - p_A)/\lVert p_B - p_A\rVert$ is frozen in A's frame at the press.
- **Motion:** stick motion across $n$ is scaled by 0.2.
- **Stiffness:** 250 N/m along $n$, 400 N/m across, 5 N m/rad about the normal.
- **Force cap:** the lead along $n$ is capped at 2 cm, so the push is at most about 5 N; across $n$ the cap is a separate 5 cm.

**Rumble:**
- **Shared mode:** $\lvert f_R\cdot n\rvert$.
- **Full teleop:** the magnitude of the peg–socket contact force.
- **Strength:** starts at 0.5 N, full strength at 10 N, a command every 0.1 s.

### 5.6 Baseline: full teleop with per-arm impedance (`scripts/controllers.py`; the Phase 3 controller)

$$
\tau = J_v^\top\big(K_p(x_d - x) - D_p v\big) + J_\omega^\top\big(-k_R\,R\,e_R - D_R\,\omega\big) + g(q) + g_{tool}(q) - B\dot q
$$

- **Gains:** $K_p$ = 400 N/m, $D_p$ = 40 N s/m, $k_R$ = 20 N m/rad, $D_R$ = 2 N m s/rad, joint damping $B$ = 0.5 N m s/rad; clipped to the torque limits.
- **Held-part weight:** $g_{tool}$ compensates it by moving the Jacobian to the part's centre of mass. Without it, the left hand sagged 7.36 mm.
- **Pad:** each hand's pose target is driven by rates in world axes, up to 0.08 m/s (0.1 until 2026-12-08). Holding L2 or R2 turns that hand's inputs into rotations in place about the world axes (the hand's own axes until 2026-12-08), at 0.4 rad/s (was 0.5). The target may lead the hand by at most 5 cm and 0.3 rad.

### 5.7 Switching (`run_teleop.py`, `scripts/session.py`)
- **Options** switches between shared and full at any time.
- **Into full teleop:** the targets start where the hands are, so the switch is bumpless.
- **Into shared mode:** re-enters START (hold), with $\bar M$ recomputed and the IVF integrator reset.
- **Square and Circle in full teleop** do nothing; the console prints that they were ignored.
- **Check:** `checks/full_teleop_check.py` tests translation, L2/R2 rotation, ignored buttons and switching both ways without jumps: 7/7 pass.

### 5.8 DualSense / DualShock mapping

Button numbers follow pygame's PS4 layout. **They have not yet been confirmed on our pad.**

| Input | Shared mode | Full teleop |
|---|---|---|
| Options (6) | switch to full teleop | switch to shared (starts again at START) |
| Square (2) | coincide: START or ALIGN → PLANES | nothing |
| Circle (1) | insert on / off: ALIGN ↔ INSERT | nothing |
| Left stick | peg hand in the common plane, relative to the socket hand | left hand along world $x$, $y$ |
| D-pad up/down (11, 12) | — | left hand along world $z$ |
| Right stick | up/down: turn the peg relative to the socket about the plane normal (both hands turn, half each) | right hand along world $x$, $y$ |
| Triangle / Cross (3, 0) | — | right hand along world $z$ |
| Hold L2 / R2 (axes 4, 5) | — | that hand's inputs turn it in place: stick up/down about world $z$, left/right about $x$, buttons about $y$ |
| Rumble | $\lvert f_R\cdot n\rvert$ | contact force magnitude |

There is no gripper command: the grasps are constraints, fixed for the whole trial. There is no clutch either. Mode switching is the Options button, and the coincide and insert buttons are the shared-control triggers.

### 5.9 Views (changed 2026-12-08 after the first user trials; `scripts/hand_cameras.py`, `scripts/display.py`)
- **Main view:** closer (hands 1.5 times as large) and looking further down, no text, shadows on. The hole is drawn with shading that gets darker with depth; this changes the drawing, not the physics.
- **Peg hand camera:** on the peg hand, always turned to the socket hand, so it looks into the hole.
- **Top view:** always in the middle plane between the hands. After the button it looks straight at the common plane at every start tilt. It replaces the socket hand's camera.
- **Axis lines** through the tools (`--axis-lines`): off by default, since they show the in-plane angles that only the operator is meant to judge.
- **Not used by the controller.** Keep the settings the same in every condition.
- **Speed:** the windows run in their own process, and the trial gets its own processor core on Windows. On the laptop on battery: 1.25 times real time holding still, 1.85 in a full scripted trial. Plugged in: 1.41 in a full scripted trial.
- **Figures:** `docs/figures/hand-cameras-ALIGN.png`, `-INSERT.png` and `operator-screen.png` show the older views of 6 December (one fixed camera per hand). Retake them before using them in the report.

### 5.10 Every adaptation from Lee 2014 (for the report's adaptation table)
1. **Robots:** two 7-DOF Pandas (8 redundant DOF) instead of two 6-DOF arms. $L$ = 1 ms instead of 2 ms.
2. **$f_R$:** from simulated contact points instead of a force/torque sensor, as the moment about B's grasp point in A's frame.
3. **Orientation error:** from rotation matrices, not Euler angles.
4. **$\bar M$:** set from Lee's eigenvalue condition and recomputed at the start of each phase, not fixed once.
5. **Added control terms:**
   - a placement task (midpoint and A's orientation) below the relative task;
   - null-space damping, joint-limit repulsion and a mid-range pull;
   - a cap on the IVF lead;
   - damped pseudoinverses.
6. **Reference:** generated online from the operator (integrated stick rates with anti-windup) and by one quintic move, instead of a pre-planned trajectory.
7. **Shared-control layer** (state machine, button move, in-plane operator reference, insertion fixture, rumble from $f_R\cdot n$): our extension, not part of Lee's method.

---

## 6. What we built, and the problems we hit

### 6.1 Phase 2 (Oct 2026)
- **Pivot:** the team pivoted from scenario 5 (delayed teleoperation) to scenario 6 on 30 Oct.
- **Paper choice:** Lee 2014 was chosen after about 20 searches and a pass over the 157 papers citing it. The closest related teleoperation work is Lu et al. 2020 (relative impedance in bimanual teleoperation with varying delay).
- **Report:** the revised Phase 2 report (6 pages, 32 references) was sent on 3 Nov.

### 6.2 Phase 3 (1–7 Nov 2026)
- **Environment:** the course environment, PyBullet 3.2.5 and Python 3.12. Teammates use conda (`environment.yml`).
  - Gotcha: conda-forge names PyBullet 3.2.5 as `3.25`.
  - Gotcha: a numpy 2.x in the user-site folder can shadow the environment's 1.26.0 (fix: `PYTHONNOUSERSITE=1`).
- **Scene, baseline and logging:** the scene at 1 kHz with force-limited grasp constraints; the per-arm impedance baseline with held-part weight compensation; `scripts/metrics.py` (success rule and measures, one CSV row per trial).
- **Pilot:** 10 teleoperated trials by one team member, with the socket shifted by a random ±10 mm. 6 succeeded (median 7.6 s, range 5.3–10.8 s) and 4 lost a grasp under the one-step rule. The data is in `pilot_results.csv`, and the report in `reports/SCE571_Group4_Phase3_Report.pdf`.
- **Problems found:**
  - PyBullet caps a constraint's force per axis, so the reported norm can reach √3 × 10 N.
  - The 12 N slip check therefore misses overloads along a single axis: a 30 N push slid the peg 363 mm out of the hand with no report. This is still open.
  - `run_trial.py` runs about 2.6× slower than real time in the GUI.
  - Closing the window was logged as "time limit"; fixed to "ended early".

### 6.3 Phase 4 (3–6 Dec 2026)
- **3 Dec:** the design was worked out from the team's whiteboard (explainer sections 0–9), with three whiteboard corrections from the paper:
  - $+\hat h$, not $-\hat h$;
  - IVF integrates the target acceleration, not the measured one;
  - $f_R$ is needed in the law, because TDE also cancels the contact torque.

  Reach checks fixed the distance (0.3 m) and the centre (0.35, 0, 1.15) m. A "hands facing" rule for the button target was added after the first rule could point the peg away from the hole.
- **5 Dec: implementation.** Problems found and fixed:
  1. The moment in $f_R$ must be about B's grasp point, and PyBullet's friction terms enter with a minus sign (Section 5.4).
  2. The size of $\bar M$, and when to compute it: unstable at $c$ = 0.5; it oscillated when too small; and it broke Lee's condition when fixed once (Section 5.3).
  3. A wrist joint reached its limit during a button move, and TDE wound up against it (the limit balances any torque, so $\hat h$ keeps growing). Fixed with joint-limit repulsion in the null space.
  4. IVF windup: fixed with a cap on its lead.
  5. **Button target near a half turn:** the axis of the shortest rotation was set by numerical noise, and once the hands did not face each other. Fixed with an explicit flip first, checked on 75 noisy cases.
  6. **Button move path:** at tilts (−90°, +90°) the left hand hit the right forearm. Later fixed for good by turning both hands, half each (item 9).
  7. **Grasp-force spike:** a 13–16 N spike for 1–3 ms at first contact dropped the part under the old rule. The new rule needs 20 ms over 12 N.
  8. **Insertion fixture:** a single cap on the whole lead let the push along $n$ use it all up. Split into separate caps along and across $n$.
  9. **Scene:**
     - `Load_peg` added its spawn offset in world axes, wrong at any tilt; it now uses the hand's own axis.
     - The up-pointing start poses had joint 2 at its limit. Fixed with a seeded IK search, elbow-out postures first.
- **5 Dec, after the team's first GUI run** (5 notes):
  - The planes now meet in the middle (both hands turn half). This also fixed the (−90°, +90°) insertion, where the right arm had run out of joint range in INSERT.
  - Elbow-out start postures.
  - No drawing while the scene is built.
  - Side panels off, and the camera taken from the user's screenshot.
  - The reported start jitter could not be reproduced headless; every start pose holds still to 0.00 mm.
- **5 Dec, wider peg grasp angles:**
  - **Asked for:** ±90°. The in-plane turn the operator needs is socket angle + peg angle.
  - **First tries:** with only B turning, a 120° turn ran the peg arm into a joint limit, and a 90° turn at (−90°, +90°) pressed the elbows together.
  - **Fix:** the shared in-plane turn plus a mid-range pull in the null space. Then every turn up to ±90° succeeded at all 25 tilt pairs (100/100).
  - **Remaining limit:** turns past −90° still failed at 4–6 of the 25 pairs. One arm's joint 5 (forearm roll) reaches its limit, the peg leaves the socket's plane by 4–8 mm (more than the 2 mm play) and jams. That is the arm's reach in those poses, not tuning.
  - **Decision:** the team chose peg angles of −60..60°.
- **5 Dec, test harness only:** the scripted operator stalled at 0.51 mm lateral error against a 0.5 mm tolerance, so the tolerance became 1 mm.
- **6 Dec: hand cameras.** The mount was chosen from rendered views:
  - closer to the plane (7 cm), the camera's own finger filled a third of the image;
  - with a 70° field of view, a peg held at 60° put the socket outside the peg camera's frame.
- **6 Dec: replication experiment.**
  - The first version brought the peg onto the socket floor at 35 mm/s: the impact reached 12.8 N and the peg moved 4.1 mm in the hand. The approach was slowed to about 9 mm/s.
  - Two of the tilt pairs first chosen ended in the same arm posture as (0, 0) after the coincide button, so two clearly different ones were added.

---

## 7. Results so far

All from runs on 2026-12-05 and 06 on the final code, unless marked otherwise.

### 7.1 Verification checks (`checks/`, headless)

| Script | What it tests | Result |
|---|---|---|
| `relative_check.py` | $J_R$ and the placement Jacobian against central differences | pass, relative error about $10^{-5}$ |
| `contact_check.py` | sign and size of the contact wrench (static press) | pass |
| `shared_control_check.py` | hold, then the coincide button, at all 25 tilt pairs | 25/25 pass (details below) |
| `full_teleop_check.py` | full-teleop translation, L2/R2 rotation, ignored buttons, switching both ways | 7/7 pass |
| `hand_camera_check.py` | saves both camera views at each state change | views checked by eye at tilts (0, 0), (45, −45), (90, −90), (−45, 90), grasp angles up to 60° |

`shared_control_check.py` details:
- **Hold:** error below 0.01 mm and 0.01°.
- **After the button:**
  - planes parallel and coincident within 0.01° and 0.01 mm;
  - distance and centre within 0.01 mm;
  - hands facing each other.
- **During the move:**
  - it takes 3.5–14.7 s;
  - peak torque is at most 0.33 of the limit;
  - arms and parts stay at least 5 cm apart. The check looks no further, and the clearance at (−90°, +90°) was 3.8 cm before the mid-range pull.

### 7.2 Scripted end-to-end trials (`run_teleop.py --script ...`, seed 1)

| Tilts (left, right) | Grasp angles (socket, peg) | Script | Result |
|---|---|---|---|
| 0, 0 | 0, 0 | shared | success at 7.6 s (button move 3.5 s) |
| 0, 0 | −30, 30 | shared | success at 7.8 s |
| 45, −45 | 15, −15 | shared | success at 11.4 s |
| −45, 90 | 15, 15 | shared | success at 15.3 s |
| 90, −90 | 0, 0 | shared | success at 18.8 s (button move 14.7 s) |
| −90, 90 | 0, 0 | shared | success at 18.8 s (failed before the "planes meet in the middle" change) |
| 0, 0 | 0, 0 | shared-miss: lines up 3 mm off, hits the rim, realigns | success at 10.3 s; axial contact force up to 12.4 N on the rim |
| 0, 0 | −30, −60 | shared, a −90° in-plane turn | success at 10.4 s |
| −90, 90 | 30, 60 | shared, a +90° in-plane turn | success at 21.6 s |
| 45, −45 | — | full: moves, L2/R2 turns, ignored presses, two switches | as expected, no grasp lost |
| random (6 seeds) | random | shared | 6/6 success, 7.7–18.8 s |

### 7.3 Robustness sweeps (scripted operator, all 25 tilt pairs per case)
- **Tilts:** the button move works at 25/25 tilt pairs (Section 7.1).
- **In-plane turns** (socket angle + peg angle):
  - turns up to ±90°: 100/100 succeed, with no arm contact;
  - +105° and +120°: 25/25 each;
  - −105°: 21/25 at each of the two angle pairs tried, (−15, −90) and (−30, −75);
  - −120°: 19/25.
  - Every failure is joint 5 of one arm at its limit (Section 6.3).
- These sweeps are printed results. **No plots exist yet.**

### 7.4 Informal gamepad tries (2026-12-05; `data/informal_gamepad_tries_2026-12-05.csv`)
One team member ran 36 trials with the pad on 5 Dec, while the code was changing through the day. Some rows come from the ±90° grasp-angle period. **They are not study data: one operator, several code versions, no plan, no counterbalancing.** Use them only to motivate design choices.
- **Outcomes:** 16 success, 12 grasp lost, 5 time limit, 3 ended early.
- **Trials that stayed in shared mode (22):**
  - 11 successes, at 12.3–82.5 s;
  - 8 grasp lost.
- **Trials run in full teleop (7; at most 6 s in shared first):**
  - 3 successes, at 68.8–110.4 s;
  - 2 grasp lost, 2 time limit.
- **The insert mode was used in only 1 of 36 trials.** The operator pushed the peg in from ALIGN, where the 5 N cap of the insertion fixture does not apply.
- **Contact forces:** among trials with contact, the peak ranged from 13.9 to 104.6 N (median 21.5 N), well above the scripted runs (at most 12.4 N). Lost grasps are the main failure.

### 7.5 Replication experiment (2026-12-06; `checks/replication_experiment.py`, data in `data/replication/`)

Lee's impedance test in our scene:
- the socket floor plays the plate and the peg's end face the pen;
- Lee's Table II sets 1–3 and $\Gamma = 50$;
- 5 contact phases per run, each holding the peg 10 mm past the floor;
- in-plane moves made out of contact.

There were 18 runs: 3 sets at 6 tilt pairs. Four arm configurations are distinct; (45, −45) and (90, −90) end in the same posture as (0, 0) and give the same numbers.

| Measure | Lee et al. | Ours (range over the 4 configurations) |
|---|---|---|
| realized stiffness, sets 1 / 2 / 3 (N/m) | 595.62 / 505.10 / 405.4 | 600.00 / 500.00 / 400.00 (within 0.002) |
| rms impedance error, whole test (N) | 0.397 / 0.419 / 0.441 | 0.28–0.30 / 0.31–0.34 / 0.31–0.36 |
| rms impedance error, steady contact (N) | not reported | 0.01–0.03 |
| peak impedance error at impacts (N) | about 4–5 (read from a figure) | 17–26 |
| peak contact force (N) | about 30 for set 1 (read from a figure) | 9.8–12.0 |
| rms tracking $X_R$ / $Y_R$ / $Z_R$, set 1 (mm) | 0.9 / 0.1 / 16.0 | 0.04–0.06 / 0.01–0.05 / 5.9 |

Other results:
- **Overshoot after lift-off** (tilts (0, 0)): 1.67, 2.66 and 3.76 mm for damping ratios 4, 5 and 6. This is the same order Lee reports.
- **Grasps:** none lost in the 180 contact transitions. Slip in the hand was at most 0.1 mm for the peg and 0.6 mm for the socket.
- **TDE condition:** the spectral radius was at most 0.973.
- **Figures:** `docs/figures/replication-run.png` and `replication-cycle.png`.

Caveats, all in the statement:
- the exact stiffness is expected in simulation (exact $f_R$, plus IVF integral action);
- the forces are lower (grasp limit 10 N per axis);
- the approach is slower (impact force is about $B$ times the speed);
- there is no writing in contact;
- Lee's eq. 17 sign, and $B$ = 700 vs 710 for set 2.

### 7.6 User study (2026-12-08; data in `data/user-study/`, statistics in `reports/user-study/SCE571_User_Study_Statistics.pdf`)
Shared control vs full teleop, within-subject: 14 participants, one counted run per mode, 120 s limit (simulated time). Everyone had the same start case: tilts (45°, 0°), socket at 15° and peg at −30° in the fingers.

| | Shared | Full teleop |
|---|---|---|
| Finished | 11 of 14 | 2 of 14 |
| Peg touched the socket | 14 of 14 | 7 of 14 |
| Lost a grasp | 0 | 0 |
| Peg path, median | 1025 mm | 1657 mm |
| Clock time / simulated time, median | 1.35 | 1.10 |

- **Success:** 9 finished only with shared, 2 with both, 3 with neither, none only with full (exact McNemar test, p = 0.004).
- **Time to finish with shared** (11 runs): median 74.2 s, range 31.6 to 108.6 s. Two full runs are too few for a mean; both of those people were faster with shared.
- **Contact force:** the peak was 109 N in one shared run (P08) and at most 33 N in the other shared runs.

Limitations the report must state:
- **The simulation ran slower in shared**, so the 120 s limit was about 163 s on the clock there and 132 s in full. With each person's own full-run clock time as the limit, it is 7 of 14 against 2 of 14 (p = 0.06).
- There was one start case and one run per mode. The course asks for repeated trials where feasible.
- Shared came first for 6 participants and full for 8.
- The gamepad tries before the counted runs were not saved under a participant number.

---

## 8. Logged data: the trial CSV (data dictionary)

`run_teleop.py` appends one row per trial to `--log` (default `trials.csv`). All times are simulated seconds.

| Column | Meaning |
|---|---|
| `date` | wall-clock date and time at the end of the trial |
| `mode` | input source: `gamepad`, `script <name>` or `no input` |
| `start_mode`, `end_mode` | controller at the start and at the end: `shared` or `full` |
| `tilt_left`, `tilt_right` | start tilt of each hand about world $x$ (deg) |
| `theta_socket`, `theta_peg` | grasp angle of each part in its hand, about EE $y$ (deg) |
| `seed` | seed of the random draws |
| `grasp_rule` | `sustained` (over 12 N for 20 ms) or `instant` (one step) |
| `peak_grasp_force_N` | largest grasp-constraint force seen |
| `time_START_s` … `time_INSERT_s`, `time_full_s` | time spent in each shared state and in full teleop |
| `switches` | number of mode switches (Options presses) |
| `peak_rumble_force_N` | largest force that drove the rumble |
| `outcome` | `success`, `grasp lost`, `time limit`, `stopped` or `ended early` |
| `sim_time_s`, `wall_time_s` | trial length in simulated and wall-clock time |
| `success_time_s` | time of success (empty otherwise) |
| `alignment_time_s` | first peg–socket contact to success. Empty if there was no contact, as in most scripted runs, which insert cleanly |
| `max_depth_mm` | deepest the peg tip got below the rim |
| `peak_contact_force_N`, `mean_contact_force_N` | peg–socket normal force, peak and mean over the steps in contact |
| `socket_displacement_mm` | largest distance of the socket from its start. In shared mode this includes the button move (304.5 mm in one run at (90, −90)), so compare it only between trials with the same tilts |
| `peg_drift_mm`, `socket_drift_mm` | largest slip of each part in its grasp |

**User-study runs (added 2026-12-08)** do not go to this CSV. `run_teleop.py --participant N` writes them to `data/user-study/user_study.xlsx`, with participant number, condition, trial, practice flag and condition order. Its "Data dictionary" sheet explains every column. The study compares shared vs full teleop and uses new data only.

---

## 9. Not done yet (do not claim these)

In rough order of importance for the remaining deliverables.

1. **Replication experiment: done 2026-12-06** (Section 7.5, statement in `docs/REPLICATION_STATEMENT.md`). Still open: a version with measurement noise or a filtered $f_R$, if the team wants to show the effect of sensor error.
2. **Baseline comparison under matched conditions.** Shared vs full teleop at the same tilt and grasp-angle cases, with plots and tables. Full teleop has no scripted operator, so this needs people. The user study (Section 7.6) covers one start case; the course asks for more than one initial condition.
3. **Ablations.** Start conditions are covered by the sweeps in Section 7.3, but nothing is plotted. Candidates the course lists:
   - IVF off ($\Gamma = 0$);
   - $f_R$ removed from the law;
   - rumble off;
   - the shared-control assistance removed, which is full teleop.
4. **Demo video:** one success, and one representative failure such as a lost grasp. Not recorded.
5. **Contact force in ALIGN.** The informal tries (Section 7.4) show operators pushing in from ALIGN without the insert button, with peaks up to 105 N and many lost grasps. The study was run without a change here. Options:
   - cap the force in ALIGN too;
   - switch to INSERT automatically at first contact;
   - warn through the rumble near the grasp limit.

   The scenario also asks for warnings when the supporting arm moves too much or loses its grasp. That is not implemented: the rumble encodes only the contact force.
6. **User-study write-up.** The study is done (Section 7.6). Still to write: question, hypotheses, instructions, practice, and the questionnaire results (the team's Google Form; NASA-TLX is in the bib).
   - The Phase 2 plan, decided 30 Oct, was the scenario's suggestion: stiff vs compliant supporting arm, with per-arm impedance in both conditions. **The compliant (soft) holder is not implemented.**
   - The team ran **shared control vs full teleop** instead. The report must explain the change.
7. **Study logging and analysis: done 2026-12-08** (`scripts/study.py`, `reports/user-study/build_user_study.py`). Participants are numbers only.
8. **Bonus claim.** The course requires an experiment against both the replication and the baseline. **No mode drives Lee's controller from the pad without the shared-control layer** (the operator commanding all 6 relative DOF). Without such a mode, the effect of our layer cannot be separated from Lee's controller.
9. **Confirm on the real pad and GUI:**
   - the button numbers (`python controller_test_ps5.py --duration 10`);
   - the stick and rotation directions;
   - how fast trials with a person run plugged in (a scripted one took 1.41 times real time).

   In the study the simulation ran slower in shared than in full, which gave people more clock time in shared (Section 7.6).
10. **Slip check carried over from Phase 3.** The 12 N constraint-force rule misses single-axis overloads. The roadmap asked for a flag based on how far the part drifts in the hand; the drift columns in the CSV already measure that drift.
11. **Points the report must state:**
    - "grasp lost" now means 20 ms over 12 N, and the Phase 3 pilot used one step;
    - `socket_displacement_mm` includes the button move;
    - most Phase 4 evidence comes from a scripted operator with ground-truth poses.
12. **Not checked:** our $J_R$ derivation has not been compared with Jamisola and Roberts 2015, which Lee cites for the experiments. Almeida and Karayiannidis 2022 (the asymmetric split, a possible holder-stiffness dial) has not been read in full or implemented.
13. **No novelty check** has been done for the shared-control layer. Call it "our extension", not "novel".
14. **Phase 3 submission:** the sources disagree on whether it was uploaded (Section 1). Confirm with the team.

---

## 10. Suggested structure for the reports and the presentation

### 10.1 Report v3 (Phase 4)
1. **Introduction:** scenario 6, the task, and what changed since the Phase 3 report.
2. **Primary method:** Lee 2014's law (Section 3.1) and the paper's own validation (Section 3.2).
3. **Implementation on two Pandas:**
   - relative kinematics, TDE + IVF, the choice of $\bar M$, $f_R$ from contacts, task priority and the null space;
   - the adaptation table (Section 5.10).
4. **Shared-control layer**, clearly separated as our extension: the DOF split, the state machine, the button move, the operator reference and the insertion fixture.
5. **Operator interface:** the mapping table, rumble, mode switching, the hand cameras.
6. **Validation:**
   - (a) replication evidence: the impedance test (Section 7.5);
   - (b) verification checks (Section 7.1);
   - (c) scripted trials across start conditions (Section 7.2);
   - (d) robustness sweeps (Section 7.3);
   - (e) the baseline comparison [TODO, Section 9.2].
7. **Failures and limitations:**
   - the joint-5 reach limit past 90° turns;
   - grasp loss from high contact forces;
   - simulator artefacts (the grasp spike, the per-axis constraint cap);
   - the scripted operator's ground-truth access.
8. **Replication statement:** use `docs/REPLICATION_STATEMENT.md` (what was reproduced, with numbers; what differs and why; what was not tested).
9. **Plan for Phase 5.**

### 10.2 Report v4 (Phase 5)
Built on v3, adding:
- the study question, hypotheses and conditions;
- participants, instructions, practice and counterbalancing;
- objective and subjective results with their spread;
- interpretation, limitations and recommendations.

### 10.3 Presentation (about 10–12 slides)
1. Problem and scenario.
2. The paper.
3. The architecture diagram (Section 5.1).
4. The DOF split by information.
5. The state machine and the button move (figures below).
6. The interface: mapping, rumble, cameras.
7. Verification and sweeps.
8. Replication evidence.
9. Baseline comparison and study results.
10. Problems we hit and how we fixed them (Section 6.3).
11. Conclusions and limitations.
12. The demo video.

### 10.4 Figures
- **Available:**
  - `docs/figures/2026-12-03-tilt90.png`: the 90° tilt case; start, the button at 0.8 m (out of reach) and at 0.3 m (reachable);
  - `docs/figures/hand-cameras-ALIGN.png` and `-INSERT.png`;
  - `docs/figures/architecture-diagram.png`: the block diagram of Section 5.1, rendered;
  - `docs/figures/replication-run.png` and `replication-cycle.png`: the replication experiment (tip height, contact force and impedance error for sets 1–3, as Lee's Figs. 13–15);
  - `docs/figures/operator-screen.png`: the whole screen during a scripted run (3D view and the stacked camera column);
  - the scene figure in the Phase 3 report.
- **To make:**
  - a state-machine diagram;
  - a 5×5 grid of the tilt-pair results;
  - the baseline plots [after 9.2]; the study has one figure, in its statistics PDF.

---

## 11. Files in the repo

| Path | What it is |
|---|---|
| `run_teleop.py` | the Phase 4 trial runner: shared control and full teleop, Options to switch, hand cameras, logging |
| `run_trial.py` | the Phase 3 pilot runner (baseline only), unchanged |
| `scripts/relative.py` | relative pose, $J_R$, the placement Jacobian, rotation helpers |
| `scripts/relative_control.py` | `RelativeTDE`: Lee's law plus the placement task and the null-space terms |
| `scripts/reference.py` | references: hold, the button target and move, the operator integrator, the insertion fixture |
| `scripts/session.py` | both controllers, the state machine, buttons, switching, rumble force, time per state |
| `scripts/contact.py` | the peg–socket contact wrench |
| `scripts/controllers.py` | per-arm Cartesian impedance (the baseline) |
| `scripts/teleop.py` | button constants, stick mappings, full-teleop rates with L2/R2, pose-target integrator |
| `scripts/scene.py` | the scene, start tilts, grasp angles, start-pose IK |
| `scripts/hand_cameras.py` | the peg hand camera, the top view and their window |
| `scripts/display.py` | the windows, in a process of their own |
| `scripts/window_layout.py` | places the 3D view and the camera window to fill the screen (Windows only) |
| `scripts/scripted_pad.py` | the scripted operator for headless tests (reads ground truth) |
| `scripts/metrics.py` | success rule and per-trial measures, CSV logging |
| `scripts/robot.py` | Panda indices, torque limits, `read_state`, `tool_gravity` |
| `checks/` | verification scripts (Section 7.1) and the reach and figure scripts of explainer 7.2 |
| `docs/shared-control-explainer.md` | the design notes, with derivations (sections 0–9) and implementation notes (section 10) |
| `docs/references.bib` | the 32 verified references |
| `docs/figures/` | figures for the reports |
| `data/informal_gamepad_tries_2026-12-05.csv` | the informal tries of Section 7.4 |
| `data/replication/` | the replication experiment (Section 7.5): `summary.csv` (one row per run), 100 Hz traces, the run commands |
| `docs/REPLICATION_STATEMENT.md` | the replication statement for report v3 |
| `pilot_results.csv` | the Phase 3 pilot trials (the report used the first 10) |
| `data/user-study/` | the user study (Section 7.6): `user_study.xlsx` and one JSON file per run |
| `reports/user-study/` | the study's statistics (PDF), the Excel export and the script that builds both |
| `reports/` | the Phase 2 and Phase 3 reports |
| `README.md` | install (conda), run, controls, known issues |

---

## 12. Key references (full BibTeX in `docs/references.bib`)
- Lee, Chang, Jamisola 2014, IEEE TIE: the primary paper.
- Jamisola and Roberts 2015, Robotics and Autonomous Systems: a compact relative Jacobian.
- Almeida and Karayiannidis 2022: an asymmetric split of relative motion between the arms.
- Hogan 1985: impedance control.
- Caccavale et al. 2008, IEEE/ASME TMech: six-DOF impedance control of dual-arm cooperative manipulators.
- Hsia et al. 1991 and Jin et al. 2008, IEEE TIE: time-delay estimation.
- Whitney 1982: assembly of compliantly supported parts (jamming, wedging).
- Lu et al. 2020, IEEE TIE: relative impedance in bimanual teleoperation with varying time delay.
- Laghi et al. 2018: shared-autonomy bimanual telemanipulation.
- Massimino and Sheridan 1993: sensory substitution for force feedback, which motivates the rumble.
- Hart and Staveland 1988: NASA-TLX.
