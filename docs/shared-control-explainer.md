# Teleoperation on a relative impedance controller: how the pieces fit

> Copied into the team repo from the project notes (written 2026-12-03, implementation notes in section 10; last copied 2026-12-08). Paths are relative to the repo root. The Lee 2014 PDF is in the team's project folder, not in this repo. For the report, start with `docs/BRIEF_FOR_REPORT_AI.md`.

SCE571 bimanual assembly · 2026-12-03 · Answers the two open questions on the whiteboard (how to combine teleoperation with relative control, and how to generate trajectories in the relative frame), plus the start-orientation experiment.

**How to read it.** Section 0 is the short answer and the decisions so far. Section 1 lists the few facts everything rests on. Sections 2 to 6 build the design from them, one step at a time. Section 7 is the experiment, 8 lists corrections to the whiteboard, and 9 gives the implementation order for this week. Section 10 (added 2026-12-05) lists what the implementation corrected or settled. Section 11 (added 2026-12-07) describes the two teleoperation modes and the gamepad mapping as built; if you only want to drive the robots, read that one. Section 12 (added 2026-12-07) explains the relative Jacobian again, in twist notation. Every item is numbered, so you can ask about it by number.

Sources: Lee, Chang, Jamisola 2014 (`papers/Lee_2014_RelativeImpedanceDualArm.pdf`); equation numbers below are theirs. "Checked in sim" means it was run on this project's code on 2026-12-03. Everything else is derived here.

---

## 0. The answer in five lines

1. Lee's controller has exactly one input that says where to go: the relative reference $(x_{Rd}, \dot x_{Rd}, \ddot x_{Rd})$.
2. So teleoperation is not a second controller running beside the relative one. It is one way to *produce* that reference: integrate the stick velocities. The button motion is another way (a quintic polynomial). A small state machine decides which one is active.
3. The 6 relative DOF split by **who has the information**:
   - **Robot (3 DOF):** the two tilts of the pad plane and the offset along its normal. These need only the gripper geometry.
   - **Operator (3 DOF):** the in-plane position (2) and the rotation about the normal (1). These need the unknown tool angles.
4. That leaves only two kinds of reference to generate: integrated operator rates, and one point-to-point quintic for the button. Nothing else needs planning.
5. For your experiment:
   - **Tilts about the camera axis** (world $x$) work. The button has to move the hands as well as turn them, because one ends up above the other (7.2).
   - **0.3 m apart works at every tilt** if the pair is centred at $(0.35, 0, 1.15)$. That leaves 10 cm between the arms and 8 cm to the table (checked, figure in 7.2). The controller has to put the pair there, which section 6.1 does.
   - **What the tilt tests:** only the robot's part, since the button removes it. To test the operator's part, randomize the tool angle in the grippers (7.3).

**Decisions so far (2026-12-03):**
- **Button:** the pad planes must *coincide*, not just be parallel (confirmed by you).
- **Start tilts:** each hand is tilted about the camera axis (world $x$) by $-90^\circ$, $-45^\circ$, $0^\circ$, $45^\circ$ or $90^\circ$.
- **After the button:** grasp points 0.3 m apart inside the common plane, pair centred at $(0.35, 0, 1.15)$. The fallback is 0.2 m.
- **Teleoperation:** in the frame of the coinciding plane (4.4).
- **TDE + IVF:** used as given, derived later if there is time.

---

## 1. Ground truths

You can take these at face value; everything below is built from them.

**G1. What the controller needs (Lee, eqs. 9–11).**

$$
\tau_u = \bar M J_R^{+}\left(v_d - \dot J_R \dot q\right) + \hat h,
\qquad \hat h = \tau_u(t-L) - \bar M \ddot q(t-L)
$$

$$
v_d = \underbrace{\ddot x_{Rd} + M_{Rd}^{-1}\left[B_{Rd}(\dot x_{Rd}-\dot x_R) + K_{Rd}(x_{Rd}-x_R) + f_R\right]}_{a_{\text{target}}} + \Gamma\left(\dot x_{R,\text{ideal}} - \dot x_R\right),
\qquad \dot x_{R,\text{ideal}} = \int a_{\text{target}}\,dt
$$

Read it as a list of inputs:
- **Measured:** $q, \dot q, x_R, \dot x_R$, and the relative contact force $f_R$.
- **Gains:** $\bar M, \Gamma, M_{Rd}, B_{Rd}, K_{Rd}$.
- **Motion:** $(x_{Rd}, \dot x_{Rd}, \ddot x_{Rd})$. Nothing else in the law says where to go.

**G2. The relative pose is a definition.** A is the socket hand (left) and B is the peg hand (right):

$$
H_R = H_A^{-1} H_B, \qquad p_R = R_A^\top (p_B - p_A), \qquad R_R = R_A^\top R_B .
$$

In your board's notation this is $H^A_B$, B expressed in A.

**G3. Grasp geometry (checked in sim).**
- The end effector is `panda_grasptarget` (link 11), the point between the fingertips.
- Both fingers slide along the EE $y$ axis. A gripped tool is squeezed along $y$, so its axis lies in the EE $x$–$z$ plane (the *pad plane*) and passes through the grasp point, at an angle $\theta$ the robot doesn't know.
- Each hand's *closing axis* is $c = R\,\hat y$, the normal of its pad plane.
- At the current start pose, the two pad planes coincide and $R_A^\top R_B = R_x(\pi)$.

**G4. The stick is a rate device.** A deflection in $[-1,1]$ means a velocity. `teleop.py` already does this: `x_d += PAD_SPEED*DT*stick`, with the lead capped at `E_MAX`.

**G5. $\dot x_R = J_R \dot q$, with $J_R \in \mathbb R^{6\times 14}$.** It has more columns than rows, so it has no inverse: $J_R^+$ is a pseudoinverse. Lee's eq. 4 gives $\ddot q = J_R^+(\ddot x_R - \dot J_R \dot q) + (I - J_R^+ J_R)\xi$, with $\xi = 0$ in the paper.

---

## 2. Relative kinematics: what $J_R$ must be

**2.1 Why derive it.** G1 needs $x_R$, $\dot x_R$ and $J_R$ in the same frame as the reference. The reference lives in A's frame, because the hole is fixed there: the insertion target doesn't move even when the holder arm moves. So we need the velocity of B *as seen from A*.

**2.2 The idea you already used.** In `robot.tool_gravity` you moved the hand Jacobian to the part's centre of mass: a point at offset $r$ on the same body moves with $v + \omega\times r$. Relative velocity is the same idea, from the other side: *B's velocity minus the velocity of the point of A's frame that B is currently passing through*. That point moves with $v_A + \omega_A \times r$, where $r = p_B - p_A$. So, in world axes,

$$
\dot p_B - \dot p_A - \omega_A \times r .
$$

You get the same result by differentiating G2 with $\dot R_A = [\omega_A]_\times R_A$. That gives $\tfrac{d}{dt}R_A^\top = -R_A^\top[\omega_A]_\times$, so

$$
\dot p_R = R_A^\top\left(\dot p_B - \dot p_A - \omega_A \times r\right), \qquad \omega_R = R_A^\top(\omega_B - \omega_A).
$$

A quick check: if A spins and B stays still, B appears to sweep past at $-\omega_A\times r$, even though it isn't moving in the world.

**2.3 In matrix form.** Use $J = [J_v; J_\omega]$ per arm (the `J` in `read_state`, arm columns only) and $-\omega_A \times r = [r]_\times \omega_A$:

$$
J_R =
\begin{bmatrix} R_A^\top & 0 \\ 0 & R_A^\top \end{bmatrix}
\begin{bmatrix} -J_{vA} + [r]_\times J_{\omega A} & J_{vB} \\ -J_{\omega A} & J_{\omega B} \end{bmatrix},
\qquad r = p_B - p_A .
$$

- The simple form $[-J_A \;\; J_B]$ misses the $[r]_\times J_{\omega A}$ term and the rotation into A. Lee writes that simple form for the world frame but says the experiments used Jamisola's expressions. I haven't checked Jamisola and Roberts 2015 against this derivation; that's still on the reading list.
- Get $\dot J_R$ by finite difference over one step, as Lee did.
- **Self-check:** step the sim once and compare $(p_R(t+\Delta t) - p_R(t))/\Delta t$ with the position rows of $J_R\dot q$. They should agree to $O(\Delta t)$.

**2.4 Orientation error.** Lee stacks Euler angles in $x_R$. With rotation matrices, use the error form you already have in `controllers.py`, applied to the relative rotation:

$$
e_R = \tfrac12\left(R_{Rd}^\top R_R - R_R^\top R_{Rd}\right)^\vee ,
$$

The orientation rows of $x_{Rd} - x_R$ are then $-R_R\,e_R$. This equals $\sin\theta$ times the axis, which is fine while the errors stay well below 90°. With a smooth reference they do. This is a deviation from Lee; say so in the report.

---

## 3. Combining teleoperation with relative control (question 1)

**3.1 The discovery.** Look at G1 again. The operator's intent can only enter through $(x_{Rd}, \dot x_{Rd}, \ddot x_{Rd})$. So the question "how do I combine them" becomes "how do I turn stick input into a relative reference". The design is then one pipeline:

![Signal flow: the operator's sticks and buttons drive a reference generator, which feeds the relative reference to Lee's law; the law sends torques to the two arms, measurements return to the law, and the contact force drives the rumble](figures/explainer-pipeline.png)

**3.2 Rate integration.** This is the same thing `teleop.py` does now, done once in A's frame instead of once per hand:

$$
\dot x_{Rd} = v_{op}, \qquad x_{Rd}(t+\Delta t) = x_{Rd}(t) + \Delta t\,\dot x_{Rd}.
$$

Section 4.4 says which components of $v_{op}$ the stick is allowed to drive.

**3.3 Why $\dot x_{Rd}$ must be the stick velocity, not zero.** Suppose you integrate the position but pass $\dot x_{Rd} = 0$. With the target dynamics (Lee eq. 6) and no contact, a reference moving at constant speed $v$ gives a steady state with $\ddot x_R = 0$ and $\dot x_R = v$:

$$
0 = B_{Rd}(0 - v) + K_{Rd}(x_{Rd} - x_R) \;\Rightarrow\; x_{Rd} - x_R = \frac{B_{Rd}}{K_{Rd}}\,v .
$$

The hand lags behind the reference, by 1 cm at 0.1 m/s if $B/K = 0.1$ s. Feeding $\dot x_{Rd} = v$ removes the lag. This is also why you integrate velocity rather than differentiate position: the stick already gives you the derivative, without noise.

**3.4 $\ddot x_{Rd}$.** A stick that jumps from 0 to full deflection is a step in velocity, so its derivative is an impulse. Two simple options:
- set $\ddot x_{Rd}=0$;
- low-pass the stick, $\dot v_f = (v - v_f)/T_f$, then use $\dot x_{Rd}=v_f$ and $\ddot x_{Rd} = (v - v_f)/T_f$, which is exact for the filter and bounded.

**3.5 Two rules carried over from `teleop.py`.**
- **Anti-windup.** Cap $\|x_{Rd} - x_R\|$ (your `E_MAX`). Otherwise, holding the stick while the peg is blocked winds the spring up, and the arm lunges when contact breaks.
- **Bumpless switching.** When the state machine changes source, the new source starts from the last reference value. A jump in $x_{Rd}$ is a jump in spring force.

---

## 4. Who controls what: shared control from information

**4.1 What the robot knows.**
- **Knows:** both hand poses, and from those both closing axes $c_A, c_B$ (G3).
- **Doesn't know:** the tool angles $\theta_A, \theta_B$ in the pad planes. Your restriction: only the operator sees those.

**4.2 Deriving the split.**
- The peg axis lies in plane B and the hole axis lies in plane A (G3). Insertion needs the two axes on one line.
- **If the two planes coincide**, both axes lie in one plane. Lining them up is then a planar problem with 3 DOF: two in-plane translations and one rotation about the common normal. Those 3 DOF depend on $\theta_A, \theta_B$, so they belong to the **operator**.
- **Making the planes coincide** takes 3 conditions, and none of them contains $\theta$, so they belong to the **robot**:

$$
\text{(C1)}\;\; c_A \times c_B = 0 \quad (\text{2 DOF: no relative tilt}), \qquad
\text{(C2)}\;\; c_A \cdot (p_B - p_A) = 0 \quad (\text{1 DOF: same plane}).
$$

- **Sufficient, not necessary.** Two tilted planes could still hold collinear axes along their intersection line. Coinciding planes is simply the choice that needs no tool knowledge.
- **Report version:** *the robot holds the DOF it can compute from the gripper geometry; the operator commands the DOF that depend on what only the operator can see.*

**4.3 Why "parallel" isn't enough.** Suppose the button made the planes parallel but 5 cm apart along their normal. Which stick command closes that gap? None: the operator owns only in-plane motion. So the button has to satisfy C1 *and* C2, and the hand distance $d_b$ has to be measured inside the common plane:

$$
c_A \parallel c_B, \qquad c_A\cdot(p_B-p_A) = 0, \qquad \|p_B - p_A\|_2 = d_b = 0.3\ \text{m}.
$$

The 0.3 m comes from the reach checks in 7.2.

**4.4 Build the split into the reference.** Don't filter the operator's command after the fact. Build the reference so that the robot's three DOF are fixed by construction. In A's frame, with $\hat y$ = A's closing axis:

$$
p_{Rd} = \begin{bmatrix} x_{op} \\ 0 \\ z_{op} \end{bmatrix}, \qquad
R_{Rd} = R_y(\psi_{op})\,R_0, \qquad R_0 = \begin{cases} R_x(\pi) & \text{closing axes opposite } (\sigma=-1) \\ I & \text{closing axes the same way } (\sigma=+1)\end{cases}
$$

$$
\dot p_{Rd} = (\dot x_{op},\,0,\,\dot z_{op}), \qquad \omega_{Rd} = \dot\psi_{op}\,\hat y .
$$

- **This is teleoperation in the frame of the coinciding plane:** two in-plane axes ($x_A, z_A$) and the rotation about the normal ($y_A$), whatever the plane's tilt in the world. A tool frame wouldn't work here, because building it needs the tool angle $\theta$, which the robot doesn't have.
- **Integrators:** three, driven by the sticks, for $x_{op}, z_{op}, \psi_{op}$.
- **Robot's DOF:** $y_{Rd} = 0$ gives C2. $R_{Rd}\hat y = \sigma \hat y$ for every $\psi$ gives C1.
- **Why it's safe:** the operator cannot command a tilt or a plane offset, even by accident.
- **Today's scene:** $\sigma = -1$ and $\psi = 0$ at the start, since $R_A^\top R_B = R_x(\pi)$ was checked in sim.
- **Stick mapping:** decide whether the sticks follow A's in-plane axes or the screen.
  - **A's axes:** simple, but the stick-to-screen mapping then changes from case to case. That becomes part of what the experiment measures.
  - **The screen:** project the camera's right and up vectors onto the plane.
  - *(Decided 2026-12-05: A's axes; see 10.5.)*

**4.5 The insertion axis (your green note).** Your $p_B - p_A$ idea is right, for a reason that comes from G3. Rotating a tool in the pad plane spins it about the pad normal through the grasp point, so the tool's axis passes through the grasp point whatever $\theta$ is. Once the operator has lined the axes up, the line through the two grasp points *is* the insertion axis:

$$
n = \frac{p_B - p_A}{\|p_B - p_A\|} \quad (\text{in A's frame; } n\cdot\hat y = 0 \text{ once C2 holds}).
$$

- **Freeze $n$ when the insert button is pressed.** If a part sits off the grasp point by $e$ along the pad, $n$ is off by about $(e_A - e_B)/d$. That error grows as the gap $d$ closes, so don't recompute $n$ during insertion.
- **Damp motion across the axis:** with $P = nn^\top$, use $v_{cmd} = P\,v + \alpha (I - P)\,v$ in the plane. $\alpha = 1$ is free motion; $\alpha = 0$ is motion on rails.
- **Stiffness during insertion:** shape it around $n$, for example $K_p = k_n P + k_\perp (I-P)$. Your README design is compliant along the insertion axis and stiff across it.
- **Rotation about the normal:** low stiffness on that axis lets a small angle error correct itself through contact (the "compliance to rotation" on the board).
- **Rumble:** drive it from $|f_R \cdot n|$, saturated.

---

## 5. Trajectories in the relative frame (question 2)

**5.1 Only one motion needs planning.** The operator's motion is generated online (Section 3). The robot's only motion is the button move: from the random start to a pose that satisfies C1, C2 and $d_b = 0.3$ m, with the pair centred at $(0.35, 0, 1.15)$. It needs a point-to-point reference.

**5.2 Why a quintic.** Start and stop at rest, and don't jump the commanded force. In G1, $\dot x_{Rd}$ enters through $B_{Rd}$ and $\ddot x_{Rd}$ enters directly, so both must be zero at each end. Write the path as $x(t) = x_0 + s(\tau)(x^* - x_0)$ with $\tau = t/T$:
- We want $s'$ to start and end *flat*: zero, with zero slope. The simplest such shape has a double root at each end: $s' = c\,\tau^2(1-\tau)^2$.
- Choose $c$ so the path covers the whole distance, $\int_0^1 s' = 1$. That gives $c = 30$, and integrating:

$$
s = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad
s' = 30\tau^2(1-\tau)^2, \qquad
s'' = 60\tau(1-\tau)(1-2\tau).
$$

In time, $\dot s = s'/T$ and $\ddot s = s''/T^2$. The peak of $s'$ is $15/8$, at $\tau = 1/2$. Lee also used fifth-order polynomial references.

**5.3 Position:** a straight line in A's frame, $p_d = p_0 + s\,(p^* - p_0)$, $\dot p_d = \dot s\,(p^*-p_0)$, $\ddot p_d = \ddot s\,(p^*-p_0)$.

**5.4 Orientation: interpolate on rotations, not on Euler angles.** Interpolating Euler angles takes a path that depends on the angle convention, isn't the shortest rotation, and can pass near a singularity. Instead, rotate about one fixed axis:

$$
\phi = \log\!\left(R_0^\top R^*\right) \ (\text{axis} \times \text{angle}), \qquad
R_d = R_0 \exp\!\left(s\,[\phi]_\times\right), \qquad
\omega_d = \dot s\,R_0\phi, \qquad \dot\omega_d = \ddot s\,R_0\phi .
$$

$\omega_d$ is in A's frame, the same frame as $\omega_R$ in 2.2. In code: `scipy.spatial.transform.Rotation.from_matrix(...).as_rotvec()` and `from_rotvec(...)`.

**5.5 The button target, step by step.** Start from the current relative pose $(p_0, R_0)$ in A's frame.
1. **B's closing axis in A's frame:** $b = R_0\,\hat y$. The fingers are symmetric, so $\sigma = +1$ and $\sigma = -1$ both give a valid plane. Compute step 2 for both, and keep the candidate whose approach axis points back at A, $(R^*\hat z)\cdot\hat z < 0$. If both do, keep the smaller rotation. *(Corrected 2026-12-03. The first version picked the nearer sign, $\sigma = \operatorname{sign}(b\cdot\hat y)$, which can leave the peg pointing away from the hole after tilts about the camera axis; checked in sim.)*
2. **Remove the tilt with the shortest rotation that takes $b$ to $\sigma\hat y$:**
   - axis $k = \dfrac{b \times \sigma\hat y}{\|b\times\sigma\hat y\|}$, angle $\alpha = \arccos(\sigma\,\hat y\cdot b)$;
   - $R^* = \operatorname{Rot}(k,\alpha)\,R_0$.

   The shortest rotation adds no twist about the normal, so the in-plane angle is left for the operator.
3. **Put B on A's plane, $d_b$ away:**
   - project onto the plane: $p_\parallel = p_0 - (\hat y\cdot p_0)\,\hat y$;
   - scale to the distance: $p^* = d_b\,p_\parallel/\|p_\parallel\|$, with $d_b = 0.3$ m.
4. **Place the pair.** The midpoint of the two grasp points goes from where it is now to $p_m^* = (0.35, 0, 1.15)$ in the world, with the same quintic timing. This runs as the second task of 6.1; the relative controller alone wouldn't do it.
5. **Duration:** $T = \tfrac{15}{8}\max\!\left(\tfrac{\|p^*-p_0\|}{v_{max}},\; \tfrac{\|p_m^*-p_{m0}\|}{v_{max}},\; \tfrac{\|\phi\|}{\omega_{max}}\right)$.
6. **Hand over to the operator.** At the end, start the operator integrators from the target: $x_{op} = p^*_x$, $z_{op} = p^*_z$, and $\psi_{op} = \operatorname{atan2}(M_{02}, M_{00})$ with $M = R^* R_0^{\top}$, where $R_0$ is the flip from 4.4. This keeps the switch bumpless.

**Edge cases:**
- If $b\cdot\hat y \approx 0$, B's plane is perpendicular to A's and both signs are equally far. The facing rule in step 1 decides.
- If $\|p_\parallel\|\approx 0$, B sits on A's normal line. Use A's approach axis $\hat z$, so B ends where A points. This happens whenever the socket hand starts at $\pm90^\circ$ (10 of the 25 pairs), and it gives the stacked pose in the 7.2 figure.

---

## 6. Which arm moves: the null space

- The relative task fixes 6 of the 14 joint DOF; 8 are left over. With $\xi = 0$ (Lee), $J_R^+$ gives the minimum-norm acceleration. That spreads the motion over both arms, so when the operator pushes the stick, the socket hand also moves toward the peg.
- **Drift.** Nothing holds the pair's absolute pose, so it can drift. 6.1 fixes this.
- **Holder dial.** The weighted pseudoinverse $J_R^{+W} = W^{-1}J_R^\top (J_R W^{-1} J_R^\top)^{-1}$ minimizes $\ddot q^\top W \ddot q$. Large weights on the holder's joints make the holder move less: that's the holder-stiffness dial for the bonus.
- **Torque:** whichever inverse you use, $\tau_u = \bar M\,\ddot q_{des} + \hat h$. TDE works with any $\ddot q_{des}$.

**6.1 Placing the pair (needed for the 0.3 m result).** The reach numbers in 7.2 hold only if the pair really ends up centred at $(0.35, 0, 1.15)$. The relative task doesn't put the pair anywhere, so give the leftover DOF a second task. Put it in the null space of the relative task, so it never disturbs the relative motion. *(Our addition, not in Lee; check it in sim.)*
- **Task 2a, midpoint:** $p_m = \tfrac12(p_A + p_B)$ tracks $p_m^*$. Jacobian $J_m = \tfrac12[J_{vA}\;\; J_{vB}]$ (3×14).
- **Task 2b, socket hand orientation:** $R_A$ is held at its start value. Jacobian $J_{oA} = [J_{\omega A}\;\; 0]$ (3×14). The button then turns only B, so the common tilt after the button equals A's start tilt, one of the five values tested in 7.2.

Stack them as $J_2 = [J_m;\, J_{oA}]$ (6×14). Write $b_R = v_d - \dot J_R \dot q$ and $b_2 = a_2 - \dot J_2 \dot q$, where $a_2$ is a PD law on the task-2 errors (with the quintic feedforward during the button move). The standard prioritized solution is

$$
\ddot q_{des} = J_R^+ b_R + (J_2 N_R)^+\left(b_2 - J_2 J_R^+ b_R\right) + N_{12}\,\xi,
\qquad N_R = I - J_R^+ J_R .
$$

- $N_{12} = I - J_{12}^+ J_{12}$, with $J_{12} = [J_R;\, J_2]$, projects onto the $14 - 12 = 2$ DOF both tasks leave free.
- $\xi = -K_N \dot q$ damps those 2 DOF (the elbows' self-motion).
- **Holder-dial version:** replace the midpoint with $\lambda p_A + (1-\lambda) p_B$. With $\lambda = 1$, the socket hand holds its position too, and the peg hand does all the moving.

---

## 7. Your experiment

**7.1 The flow.**

| State | Entered by | Reference source | Operator | Robot |
|---|---|---|---|---|
| START | trial begins | hold | — | each hand at a random tilt |
| PLANES | button | quintic to the 5.5 target | locked out | C1, C2, 0.3 m apart, pair to $(0.35, 0, 1.15)$ (6.1) |
| ALIGN | quintic finished | sticks drive $x_{op}, z_{op}, \psi_{op}$ (4.4) | lines up peg and hole | holds C1, C2 |
| INSERT | button (freezes $n$) | stick along $n$, motion across it damped (4.5) | pushes in, feels rumble | holds C1, C2, fixture |
| DONE | depth reached | hold | — | — |

**7.2 Reachability (checked in sim).** Tilting about the camera axis is possible. The cost is that the button can't only rotate the hands: it also has to move them so the planes coincide (sketch below). How far apart the hands can then be depends on reach and on where the pair sits. Method:
- I used your `load_panda` IK, with the hands facing each other and the planes coinciding.
- The pair is placed symmetrically about a chosen centre.
- A pose counts as reachable if the error is under 5 mm and 2°, within joint limits.

| Common tilt after the button | Centre $(0.5, 0, 1.127)$, the current start height | Centre $(0.35, 0, 1.15)$, chosen |
|---|---|---|
| $0^\circ$ | 0.2 to 0.8 m | 0.2 to 0.8 m |
| $\pm45^\circ$ | 0.2 to 0.6 m | 0.2 to 0.8 m |
| $\pm90^\circ$ (hands stacked vertically) | 0.2 m only | 0.2 to 0.3 m |

**How the centre was chosen.** I searched centres for one that reaches 0.3 m at every tilt.
- **Reach:** a block of centres works, $x = 0.35$ to $0.45$ m and $z = 1.00$ to $1.15$ m.
- **Table clearance** then decides. The lowest arm link clears the table by −6.8 cm (inside it) at $z = 1.00$, 3 cm at $z = 1.10$ and 8 cm at $z = 1.15$.
- **Result:** $(0.35, 0, 1.15)$ reaches 0.3 m at every tilt, with at least 8 cm to the table and 10 cm between the arms. At $\pm90^\circ$, 0.3 m is also the limit there: 0.4 m fails.
- 0.3 m leaves room for the approach. From `scene.py`, the peg tip sits 9 cm from its hand and the socket rim 4 cm from the other, so contact starts at a hand distance of about 0.13 m.

**The 90° case, rendered from the sim** (`checks/show_tilt90.py`; add `--gui --case 0.3` to orbit it yourself):

![The 90-degree tilt: start, after the button at 0.8 m (out of reach), after the button at 0.3 m (reachable)](figures/2026-12-03-tilt90.png)

- **Left (start):** both hands tilted 90°. A points down and B points up, and their pad planes are parallel but 40 cm apart.
- **Middle (0.8 m):** A would need to be 1.53 m high. It misses by 18 cm, and the lower arm goes into the table.
- **Right (0.3 m, centred at $(0.35, 0, 1.15)$):** both hands reached. A is above pointing down and B is below pointing up, so the peg aims into the socket.

Other results:
- All start poses, with each hand tilted in place, are reachable.
- Tilts about world $y$ (the left-right axis) would avoid the vertical stacking. You chose the camera axis, and it works with the placement above.
- *(Corrected 2026-12-03. The first version only tested 0.8 m at one centre and read as "only reachable at 0°".)*

**Where the camera looks (checked).** The GUI camera set in `build_scene` looks along $(0.87,\,0,\,-0.5)$: world $x$, tilted 30° down. Screen-right is world $-y$ and screen-up is about world $z$. So a tilt "about the camera axis" is the tilt about world $x$ tested above.

**Why the tilt axis matters.** The hands sit left and right on the screen (along world $y$). Through the camera, each pad plane appears roughly edge-on, as a line:

![The pad planes seen from the camera: (a) no tilt, one line through both hands; (b) both hands tilted 45 degrees, two parallel planes 28 cm apart; (c) after the button, the planes coincide and B sits 0.21 m higher than A](figures/explainer-tilt-planes.png)

- A tilt about the camera axis rotates each plane about an axis *perpendicular* to the line A–B. Once tilted, the plane through A misses B, so coinciding planes force the hands off their line, up to vertical stacking at $\pm 90^\circ$.
- At $\pm 90^\circ$ for the socket hand, B lies on A's normal line, so the in-plane direction comes from the edge-case rule in 5.5 (10 of the 25 pairs).
- A tilt about the left-right axis (world $y$, each hand's approach axis) rotates each plane about the line A–B itself. On screen the planes tip toward or away from you, but both always contain A–B, so the button only rolls a hand; nothing moves up or down.
- **Caveat:** these are static checks of the end poses. They say nothing about collisions *during* the button motion, or about the real controller's accuracy. Watch the first runs, and rerun the checks once the controller works.
- **Scripts in `checks/`:**
  - `reach_distance_check.py [--centre X Z]`: the table above;
  - `show_tilt90.py`: the figure;
  - `reach_check.py`: start poses;
  - `frame_check.py`: G3.

**7.3 What the tilt tests, and what it doesn't.** Walk through one trial in the current sim:

1. Both hands start tilted.
2. The button turns and moves them until the planes coincide.
3. Both parts are attached along their hand's pointing axis (EE $z$). So after the button, the peg already points straight at the hole and sits on the hole's axis line.
   - *Checked* for all 50 tilt pairs (both tilt axes), with the facing rule of 5.5: 0.0° between the axes and 0.0 cm off the line.
   - The exception is the 10 undefined pairs from 7.2.
   - Script: `checks/after_button_check.py`.
4. The operator's alignment step has nothing to align: they just push forward.

So all 25 tilt pairs give the operator the *same*, easy job.
- **Why:** a tilt rotates the pad plane, and the button's whole job is to undo plane rotations. The tilt never reaches the operator.
- **What the operator's job is about:** what happens *inside* the plane, namely which way the peg points within the plane and how far it sits to the side. The tilts change neither.

What does reach the operator (the button leaves it alone):
- **The grasp angle $\theta$:** the peg (or socket) held crooked in the fingers, rotated about EE $y$. This makes your restriction ("only the operator knows the orientation") real.
  - In `attach_to_arm`, set `parentFrameOrientation`; `createConstraint` accepts it (checked).
  - Rotate the part's spawn pose by the same angle, or the constraint yanks it on the first step.
- **Spawn bug to fix first.** `Load_peg` adds its 4 cm offset in world axes (`[0, 0.04, 0]`), which is right only at the default start. With any tilt, the peg spawns in the wrong place. Apply the offset along the hand's own $z$ instead, $x + R\,[0, 0, 0.04]^\top$, as `show_tilt90.py` does.
- **A start rotation of one hand about the plane's normal** (world $z$ at the start pose). It's simpler to set up. But the robot could undo it if it wanted to, so it's a weaker test of the restriction than $\theta$.

**Suggested split.** Tilts show that the *button* works from many starts (the robot side). Grasp angles show the *operator* side. 25 tilt pairs times several grasp angles is too many trials for this week, so pick a few of each.

---

## 8. Corrections to the whiteboard

1. **Sign of $\hat h$.** It's $+\hat h$ (Lee eq. 9). From $\tau = \bar M\ddot q + h$, the torque has to *supply* $h$.
2. **What IVF integrates.** $\dot x_{R,\text{ideal}} = \int a_{\text{target}}\,dt$, the impedance model's acceleration (G1), not the measured $\ddot x_R$. Integrating the measured one gives back $\dot x_R$, and the IVF term is then always zero.
3. **"$(\ddot x_R - \dot J\dot q) = \ddot q$?"** No: $J_R$ is 6×14. Use G5.
4. **TDE cancels contact.**
   - The contact torque $\tau_e$ sits inside $h$, so $\hat h$ cancels it. Compliance comes back only through the $f_R$ term.
   - Lee measures $f_R$ with a wrist force/torque sensor. Your README already plans "contact force from PyBullet contact points". Sum $\sum_i f_i$ and $\sum_i r_i \times f_i$ over the peg–socket contacts, about A's grasp point, in A's frame. *(Corrected 2026-12-05: about **B's** grasp point; see 10.1.)*
   - The more realistic alternative is `enableJointForceTorqueSensor` (checked available), but it includes the hand's own weight.
   - With $f_R = 0$ the arm tracks position stiffly through contact.
5. **Tuning (Lee, Sec. III-C and Appendix).**
   - $L$ = one control step (2 ms in Lee, 1 ms here). $\tau_u(t-L)$ is the torque you sent on the previous step.
   - $\bar M$ is a constant diagonal matrix: start small and raise it. The TDE error stays bounded if the eigenvalues of $I - M^{-1}\bar M$ lie inside the unit circle. *(Updated 2026-12-05: here it has to be about 0.08 diag(M), neither smaller nor larger, and it is recomputed when each phase starts; see 10.2 and 10.3.)*
   - $\Gamma = 50$ on every axis in Lee: the highest value without chatter.

---

## 9. Implementation order for this week

Each step can be tested alone before the next one starts.

1. **`scripts/relative.py`:** $p_R, R_R$ (G2), $J_R$ (2.3), $\dot J_R$ by finite difference. *Test:* the finite-difference check in 2.3.
2. **Lee's law** (G1 + 2.4), with $f_R$ from contact points, and the placement task of 6.1. *Test:* hold a fixed $x_{Rd}$ and midpoint, then move both smoothly with the quintic and compare against the reference.
3. **`scripts/reference.py`:** the rate integrator with feedforward and anti-windup (3.2–3.5), the button target and quintic (5.5, with $d_b = 0.3$ m and $p_m^* = (0.35, 0, 1.15)$), and the fixture (4.5).
4. **State machine and buttons** (7.1), with rumble from $f_R\cdot n$.
5. **Experiment setup:**
   - fix the `Load_peg` spawn offset (7.3);
   - random start tilts about the camera axis, $-90^\circ$ to $90^\circ$ in $45^\circ$ steps, per hand;
   - random grasp angles (7.3);
   - log per trial the case, time in each state, peak $\|f_R\|$ and success (extend `metrics.py`).

---

## 10. What the implementation changed (added 2026-12-05)

The design is now code: `run_teleop.py` and the modules it uses. How to run it, the button map and the test results are in `README.md` (section "Shared control and full teleop") and `docs/BRIEF_FOR_REPORT_AI.md`. Building it corrected or settled these points.

1. **The moment in $f_R$ is about B's grasp point, not A's (corrects 8.4).**
   - $f_R$ is the wrench that pairs with the relative twist $(\dot p_R, \omega_R)$, so the power it delivers is $f\cdot\dot p_R + m\cdot\omega_R$.
   - $\dot p_R$ is the velocity of **B's** grasp point relative to A. So $m$ must be the moment about that point.
   - Code: `scripts/contact.py` sums the contact forces on the peg and their moments about B's grasp point; `scripts/session.py` rotates both into A's frame.
2. **Size of $\bar M$ (replaces "start small" in 8.5).**
   - Write $\bar M = c\,\mathrm{diag}(M)$. Then $M^{-1}\bar M = c\,M^{-1}\mathrm{diag}(M)$. Its eigenvalues are real and positive, because $M^{-1}\mathrm{diag}(M)$ is similar to the symmetric positive definite matrix $\mathrm{diag}(M)^{1/2} M^{-1}\mathrm{diag}(M)^{1/2}$.
   - So Lee's condition (the eigenvalues of $I - M^{-1}\bar M$ inside the unit circle) holds exactly when $0 < c\,\lambda_i < 2$ for every eigenvalue $\lambda_i$ of $M^{-1}\mathrm{diag}(M)$, that is, when $c < 2/\lambda_{\max}$.
   - This Panda model's $M$ is strongly coupled: $\lambda_{\max} \approx 20$ at the start poses. So $c$ must be below about 0.1. $c = 0.5$ gave a spectral radius of 9.2, and the arms went unstable in sim.
   - **Too small is also bad here.** In a hold right after full teleop (checked in sim), the hand speed grew to 100 mm/s with $c$ = 0.04–0.06 and to 46 mm/s with 0.06–0.08. With 0.08 on both arms it settled at 4 mm/s.
   - **The rule in the code:** per arm, $c = \min(0.08,\; 1.8/\lambda_{\max})$. That is the largest $c$ up to 0.08 that keeps Lee's condition with a 10 % margin. The spectral radius comes out at about 0.97.
3. **When $\bar M$ is computed (a small departure from Lee, who fixes it once).**
   - $\bar M$ is recomputed at the pose where each phase of the shared controller starts: entering START (also when switching from full teleop) and each coincide press. Within a phase it stays constant, as in Lee.
   - **Why not once?** With $\bar M$ fixed at the scene's start pose ($c = 0.137$ at tilts $(-90^\circ, +90^\circ)$), $M(q)$ changed enough during the button move that the spectral radius reached 1.14 at $t = 4.5$ s, and the torques saturated. The same would happen after full teleop had moved the arms far from the start.
   - **Why not every step?** Tried: it lets $c$ drift down with the pose, into the oscillating range above.
   - With the rule above, the largest spectral radius along the $(\pm90^\circ, \mp90^\circ)$ button moves is 0.97 (checked in sim).
   - When $\bar M$ changes, the next estimate still uses the old one for the step it looks back at: $\hat h = \tau(t-L) - \bar M(t-L)\,\ddot q(t-L)$.
4. **Two additions to Lee's law.**
   - **Joint-limit repulsion,** in the null space left over after both tasks. Without it, a wrist joint reached its limit during a button move. TDE then held a saturated torque against the limit, because the limit balances whatever torque is applied, so $\hat h$ keeps growing.
   - **A cap on the IVF integrator's lead** (0.05 m/s and 0.3 rad/s), as anti-windup.
5. **Stick mapping (settles 4.4): A's in-plane axes, not the screen.** At a $90^\circ$ tilt the plane is edge-on to the camera, so the screen projection has nothing to project onto.
   - Left stick up/down moves B along A's $x$, and left/right moves it along A's approach axis $z$.
   - Right stick up/down turns B about the plane's normal (left/right until 2026-12-08).
6. **Button move near a half turn (5.5).** Two fixes.
   - **The target.** When B's closing axis must turn by almost $180^\circ$, the axis of the shortest rotation, $b\times\sigma\hat y$, is set by numerical noise. In sim it once gave a target in which the hands did not face each other.
     - The code now first flips B about A's $x$ axis, made perpendicular to $b$; for our tilts that is the camera axis.
     - Then it finishes with the small shortest rotation.
     - This was checked on 75 noisy cases.
   - **The path.** A rotation by $\pi$ can go either way round its axis, and at tilts $(\pm90^\circ, \mp90^\circ)$ the choice decides whether B's forearm sweeps across A's hand.
     - At $(-90^\circ, +90^\circ)$ it did: the left hand hit the right forearm at $t = 5.0$ s, while the controller tracked the reference exactly.
     - Rule: near a half turn, turn the way in which B's approach axis points at A halfway through the move. B's forearm then stays on the far side. Both pairs pass with this rule (5 cm clearance).
     - *Superseded later on 2026-12-05 by item 11:* both hands now turn, and the way round is chosen so that B ends in front of A.
7. **Friction in the contact wrench.** With the peg as body A in `getContactPoints`, the two lateral-friction terms enter with a minus sign. `checks/contact_check.py` checks this: a free peg stands in a fixed socket and is pushed sideways, below the friction limit. At rest, the summed contact force must balance gravity and the push, and its moment about the peg's centre of mass must be about zero.
8. **When a grasp counts as lost.**
   - At the first step of any contact, Bullet puts a 1–3 ms spike of 13–16 N into the grasp constraints, while the part moves less than 0.1 mm in the hand.
   - The pilot's rule (over 12 N for one step) drops the part on that spike.
   - The new runner requires 20 ms over 12 N. `--grasp-rule instant` restores the old rule, and the rule is logged with each trial.
9. **Insertion fixture (4.5).**
   - The anti-windup cap is split along and across $n$.
   - Along $n$ the lead is capped at 2 cm, so the push is at most $250 \times 0.02 = 5$ N.
   - Across $n$ the cap is a separate 5 cm, so a sideways correction still gets through while the peg presses on the rim. With one cap on the whole lead, the push along $n$ used it all up.
10. **Done from 7.3.**
    - `Load_peg` now spawns the peg at the hand pose.
    - Grasp angles are an option (`--grasp-angle`).
    - Start poses near a joint limit get a seeded IK search; the up-pointing starts had joint 2 at its limit.
11. **The planes meet in the middle (your request, 2026-12-05; changes 5.3–5.5).**
    - Before: A's orientation was held and B turned through the whole correction $\exp([\phi]_\times) = R^* R_0^\top$ (A's frame).
    - Now the correction is split in half about the same world axis: A turns by $-\phi/2$ and B by $+\phi/2$. With $u = \phi/2$:
      - A's reference is $R_A(s) = R_{A0}\exp(-s[u]_\times)$, so $\omega_A = -\dot s\,R_{A0}u$ and $\dot\omega_A = -\ddot s\,R_{A0}u$. It runs in the placement task (6.1), with these as feedforward.
      - The relative rotation is unchanged: $R_R(s) = \exp(2s[u]_\times)R_0 = R_0\exp(s[R_0^\top\phi]_\times)$, the 5.4 path. B's world orientation is $R_A R_R = R_{A0}\exp(s[u]_\times)R_0$, so B turns by $+su$ about the same axis $R_{A0}u$ as A.
    - B's end position (replaces 5.5 step 3): B's start position seen from A's **end** frame, $\exp([u]_\times)p_0$, projected onto the plane and scaled to $d_b$; call it $p_1$.
    - B's path (replaces 5.3): $p(s) = \exp(s[u]_\times)\,q(s)$, where $q(s) = p_0 + s\,(q_1 - p_0)$ and $q_1 = \exp(-[u]_\times)p_1$. In the world, $R_A(s)\,p(s) = R_{A0}\,q(s)$, so B moves along a straight line relative to A.
    - Near a half turn: of the two ways round, keep the one that leaves B in front of A at the end (largest $z$ of $\exp([u]_\times)p_0$). This replaces the path rule in item 6.
    - The target $R^*$, $\sigma$ and the hand-over in 5.5 step 6 are unchanged; the operator's reference starts from A's end orientation.
    - Code: `ButtonMove` in `scripts/reference.py`. Results: `docs/BRIEF_FOR_REPORT_AI.md` (section 7).
12. **Start of the GUI run (your notes, 2026-12-05).**
    - **Up-pointing start poses** (left hand at $-90^\circ$, right hand at $+90^\circ$): the IK search used to keep the first contorted solution with enough joint margin. It now tries a fixed elbow-out posture for each arm first (`NATURAL_SEEDS` in `scripts/scene.py`), and otherwise keeps the first solution whose elbow points away from the other arm. Joint margins are 0.66 and 0.76 rad.
    - **Hand jitter at the start:** not reproduced headless. With every start tilt, the hands, fingers and parts move 0.00 mm in the first 3 s. A likely cause is that the GUI drew the arms while the IK search reset their joints over and over. The window now stops drawing while the scene is built.
    - **View:** the side panels (parameters and the RGB, depth and segmentation previews) are off, and the camera is the one from your screenshot (distance 1.0 m, yaw $-90^\circ$, pitch $-53.2^\circ$, target $(0.40, 0, 0.77)$).
13. **Wider peg grasp angles, and the in-plane turn is shared (your request, 2026-12-05; changes 4.4).**
    - You asked for the peg's angle in the fingers to go from $-90^\circ$ to $90^\circ$. After the sweeps below you chose $-60^\circ$ to $60^\circ$: `--grasp-angle random` draws the peg from that range in $15^\circ$ steps (9 values, was $\pm30^\circ$). The socket keeps $-30^\circ$ to $30^\circ$.
    - The in-plane turn the operator must make is $\theta_{socket} + \theta_{peg}$ (the hands face each other). With $\pm90^\circ$ pegs that is up to $120^\circ$; with the final range, at most $90^\circ$.
    - **With A's orientation held (before),** B made the whole turn. At tilts $(0, 0)$ with angles $(-30^\circ, -90^\circ)$ the peg arm reached a joint limit $9^\circ$ short of alignment, and the trial timed out. At tilts $(-90^\circ, +90^\circ)$ with the peg at $-90^\circ$, the elbows pressed on each other at 100–400 N for about 35 s.
    - **Now both hands share it, as in the button move (item 11).** When the operator's $\psi$ has changed by $\delta$ since ALIGN began, A's reference turns by $\alpha = -\delta/2$ about its own $y$ (the plane normal), $R_A = R_{A1}R_y(\alpha)$, and B turns by the rest, $+\delta/2$. The relative reference $R_R = R_y(\psi)R_0$ is unchanged.
    - The translation was already shared, because the placement task holds the midpoint. Now the rotation is too.
    - **Frames.** The sticks and the integrators $x_{op}, z_{op}$ stay in frame A1 (A's frame when ALIGN began), so the stick directions don't turn on screen with A. The relative reference in A's current frame is $p_{Rd} = R_y(\alpha)^\top (x_{op}, 0, z_{op})$, so B's position relative to A in the world does not depend on the turn. Its velocity feedforward is $\dot p_{Rd} = R_y(\alpha)^\top v + \tfrac12 w\,\hat y\times p_{Rd}$, and A's is $\omega_A = -\tfrac12 w\,R_{A1}\hat y$.
    - The insertion axis $n$ is still frozen in A's frame, so it turns with the socket; the fixture uses it in frame A1 as $R_y(\alpha)\,n$.
    - The share is `TURN_SHARE_A` in `scripts/reference.py` (0.5; 0 restores the old behaviour).
    - **Mid-range pull (our addition).** In PLANES, ALIGN and INSERT, the null space left after both tasks also pulls every joint towards the middle of its range, $\xi \mathrel{+}= K_C\,(q_{mid} - q)/q_{half}$ with $K_C = 5\ \mathrm{s^{-2}}$. It moves the elbows, not the hands. The repulsion of item 4 acts only within 0.3 rad of a limit, and at $90^\circ$ turns that came too late: at tilts $(90^\circ, 45^\circ)$ with the peg at $-90^\circ$, the peg arm's joint 5 hit its limit, the arm jumped and the grasp was lost. With the pull, that case succeeds, and the elbow contact at $(-90^\circ, +90^\circ)$ is gone. It is off in START, so nothing moves while a trial starts.
    - **Where the limit is** (sweeps of the scripted operator over all 25 tilt pairs, each turn below at 25 pairs):
      - turns of $\pm90^\circ$ ($(0, \pm90)$, $(\pm30, \pm60)$): 100/100 succeed, no arm contact;
      - $+120^\circ$ $(30, 90)$ and $+105^\circ$ $(30, 75)$: 25/25 each;
      - $-105^\circ$ $(-15, -90)$ and $(-30, -75)$: 21/25 each; $-120^\circ$ $(-30, -90)$: 19/25.
      - Every failure is joint 5 (forearm roll) of one arm at its limit. The arm then can't hold the peg in the socket's plane (4–8 mm off, against 2 mm of play), and the peg jams on the rim. The pull doesn't help there, because the hand orientation itself puts joint 5 at the limit: it is the arm's reach in that pose.
      - Hence $-60^\circ$ to $60^\circ$ for the peg with the socket's $\pm30^\circ$.
14. **A camera on each hand (your request, 2026-12-06).**
    - With `--gui`, a second window shows one camera per hand (`scripts/hand_cameras.py`; `README.md`). Each camera is fixed to its EE frame at $(0, \pm 0.14, 0)$ m, aimed at $(0, 0, 0.10)$ m, with an $80^\circ$ vertical field of view and image up along the hand's $x$.
    - The socket camera is on A's $+y$ side and the peg camera on B's $-y$ side. After the button $y_B = -y_A$ (5.5), so both cameras look at the common plane from the same side. In their images, A's $x$ points up and A's $z$ to the right. These are the axes of the left stick in ALIGN (4.4). So in the socket camera the peg moves the way you push the stick. The peg camera rides on the peg, so there the peg stays put and the socket moves the opposite way. *(Corrected 2026-12-07: this said the peg moves the same way in both views.)*
    - The cameras sit off the plane, so a grasp angle (a turn about $y$, inside the plane) never puts a part in front of its own camera. Closer to the plane, at 7 cm, the camera's own finger filled a third of the image; with a $70^\circ$ view, a peg held at $60^\circ$ put the socket outside the peg camera's frame.
    - The controller does not use the images. They are for the operator only, like the GUI view. In a user study, keep them the same in every condition.
    - **Cost (measured in the GUI the same day).** A scripted 12.9 s trial took 54.6 s of wall time with the cameras at first, against 36.1 s without. Shadows in the main view were the larger cost: with them off, 25.7 s without the cameras and 37.2 s with them. The images are now 320 × 240, at about 7 frames a second (39.4 s); a lower share of rendering time saved little.
    - **Layout (later on 2026-12-06, your request).** The two images are stacked, the socket camera on top. At the start the PyBullet window and the camera window are placed to fill the screen, the 3D view on the left and the cameras in a full-height column on the right (`scripts/window_layout.py`, Windows only). Each frame is scaled to the window, which costs a little: 37 ms per frame and about 5 frames a second in a scripted run at full height.

15. **Changes after the first user trials (your notes, 2026-12-08).** Details are in `README.md`, section 4.
    - **Views:** the main camera is closer and looks further down, has no text, and shadows are back on. The hole is drawn with shading that gets darker with depth. The peg hand's camera now always points at the socket hand. The socket hand's camera is replaced by a top view in the middle plane between the hands. Item 14 describes the older cameras.
    - **Top view:** its direction is (line from A to B) $\times$ world $x$. After the button that is the plane's normal $\hat y_A$ at every start tilt, so in-plane offsets and angles appear undistorted.
    - **Axis lines** through the tools are optional and off by default, because they give away the in-plane angles that only the operator is meant to judge (4).
    - **Sticks:** in full teleop, L2/R2 turn a hand in place about the world axes: $R_d \leftarrow \exp([\omega]_\times \Delta t)\, R_d$. Stick up/down turns about $z$, left/right about $x$, the buttons about $y$. In shared mode the turn is on the right stick's up/down.
    - **Start cases:** tilts up to 45°, socket up to 15° and peg up to 30° by default; the older ranges with `--hard`. The 120 s limit is unchanged.

---

## 11. Teleoperation modes and gamepad mapping (added 2026-12-07)

This section describes the code as it is (`run_teleop.py`, `scripts/teleop.py`, `scripts/session.py`).

### 11.1 Two modes, one gamepad

| | **Shared** (default) | **Full teleop** (baseline) |
|---|---|---|
| Controller | Lee's relative impedance with TDE + IVF, plus our shared-control layer | one Cartesian impedance controller per arm (400 N/m, 20 N m/rad), the Phase 3 controller |
| What you command | 3 DOF: where the peg is inside the common plane, and its angle in it | 12 DOF: position and orientation of both hands |
| What the robot does by itself | makes the pad planes coincide and keeps them so (C1, C2 of 4.2); keeps the pair centred | holds each hand at your last target |
| Frame of your commands | the socket hand's frame | world axes, for moving and for turning |

**Options** switches between the two at any time, without a jump: the new controller starts from where the hands are.

![The two modes and the states of the shared mode, with the button that causes each transition](figures/explainer-modes.png)

### 11.2 Shared mode, step by step

1. **START.** Both hands hold where they are.
2. **Square: PLANES.** The robot turns and moves both hands until the pad planes coincide, 0.3 m apart (5.5, 10.11). It takes 3.5 to 15 s, and the sticks do nothing.
3. **ALIGN.** You line the peg up with the hole using the sticks. The robot holds the other 3 DOF.
4. **Circle: INSERT.** The insertion axis $n$ is frozen (4.5). Sideways motion and turning are scaled to 20 %, the push along $n$ is capped at about 5 N, and the controller is softer along $n$.
5. **Circle** again returns to ALIGN. **Square** in ALIGN runs the button move again.

Use INSERT for the push. If you push the peg in from ALIGN there is no 5 N cap, and in the informal tries this gave large contact forces and lost grasps.

### 11.3 Gamepad mapping

"Up", "down", "left" and "right" are stick directions. Button numbers are pygame's PS4 layout (confirm on your pad with `pixi run pad-test`).

| Input (number) | Shared mode | Full teleop |
|---|---|---|
| Options (6) | switch to full teleop | switch to shared (back to START) |
| Square (2) | coincide: START or ALIGN to PLANES | nothing |
| Circle (1) | insert aid on / off | nothing |
| Left stick up / down | peg along the socket hand's $x$ (away from / toward the camera) | left hand forward / back (world $x$) |
| Left stick right / left | peg away from / toward the socket (the socket hand's $z$) | left hand right / left (world $y$) |
| Right stick right / left | nothing | right hand right / left (world $y$) |
| Right stick up / down | turn the peg about the plane's normal $\mp\hat y_A$ | right hand forward / back (world $x$) |
| D-pad up / down (11, 12) | nothing | left hand up / down |
| Triangle / Cross (3, 0) | nothing | right hand up / down |
| L2 held | nothing | the left hand's three inputs turn it instead of moving it |
| R2 held | nothing | the right hand's three inputs turn it instead of moving it |

**Turning in full teleop** (trigger held). The same three inputs turn the hand in place about the **world** axes (its own axes until 2026-12-08). Directions are for hands that face each other:

| Input of that hand | Rotation |
|---|---|
| stick up / down | about world $z$: up moves the fingertips away from you (left hand $+z$, right hand $-z$) |
| stick right / left | about world $x$: right turns the hand clockwise in the main view ($+x$) |
| D-pad up / down (left), Triangle / Cross (right) | about world $y$: up / Triangle tips the hand's upper side away from you ($+y$) |

In shared mode, pushing the right stick up moves the peg's tip up in the top view, at every start tilt (changed from left/right on 2026-12-08). The rotation directions have not yet been tried on the real pad.

### 11.4 How a stick becomes a motion

The sticks set **velocities**, not positions (G4, 3.2). A deflection below 0.08 counts as zero. The target is never allowed to run far ahead of the hand, so holding the stick against an obstacle cannot build up a large force (3.5).

| | Shared | Full teleop |
|---|---|---|
| Speed at full stick (20% slower since 2026-12-08) | 0.08 m/s, 0.32 rad/s | 0.08 m/s, 0.4 rad/s |
| Largest lead of the target | 5 cm, 0.2 rad (INSERT: 2 cm along $n$) | 5 cm, 0.3 rad |

### 11.5 What you see and feel

- **Rumble:** starts at 0.5 N of contact force and is at full strength at 10 N. In shared mode it follows the force along the insertion axis; in full teleop, the whole peg–socket contact force.
- **Screen:** the main 3D view has no text. The camera window has the peg hand's camera on top, which always points at the hole, and the top view below, with the mode and state at the bottom (10.15). After the button, the left stick moves the peg up/down and left/right in the top view.
- **Trial end:** success (peg 30 mm into the socket), a lost grasp, the time limit, Ctrl+C or closing the main window.

---

## 12. The relative Jacobian in twist notation (added 2026-12-07)

This section gets the $J_R$ of 2.3 a second way, from the two arms' space Jacobians and adjoints.

**Order used here: rotations on top, translations on the bottom**, $[\omega;\, v]$. Section 2.3 and the code use the opposite order. The content is the same, with the two block rows swapped.

**The steps, in short.** The controller tracks the position of B's hand as seen from A, $p_R = R_A^\top r$ with $r = p_B - p_A$. So $J_R$ has to return $[\omega_R;\, \dot p_R]$.

1. Each arm's space Jacobian gives the twist of its hand wrt the world, expressed in the world ($W$): $J_{sA}\dot q_A$ and $J_{sB}\dot q_B$.
2. Subtracting them, $[-J_{sA}\;\; J_{sB}]\,\dot q$, gives the twist of b wrt a, expressed in the world.
3. **Change of frame:** $\mathrm{Ad}_{aW}$ expresses that twist in a. Its angular part is already $\omega_R$, but its linear part $v$ is not yet $\dot p_R$ (12.1).
4. **Move to B's hand:** $\dot p_R = v + \omega_R \times p_R$. This keeps A's axes and puts the origin at B's hand.

### 12.1 What a twist is, and why a rotation shows up in the linear part

**Because $\omega$ doesn't say where the rotation axis is.** It only gives the axis direction and the speed. The location has to be stored somewhere, and a twist stores it in $v$.

A twist is six numbers, $(\omega, v)$, that give the velocity of *every* point of a rigid body at one instant. A point at position $x$ moves with

$$
v + \omega \times x .
$$

Put $x = 0$ and you get $v$. So $v$ is the velocity of the body (imagined extended) at the frame's origin.

**Where the linear part comes from.** Suppose the body only rotates, about an axis through a point $c$. Each point moves with

$$
\omega \times (x - c) = \underbrace{\omega \times x}_{\text{rotation about the origin}} + \underbrace{(-\omega \times c)}_{\text{same for every point}} .
$$

The second term is the same for every point, so it looks like a translation. That is $v$. In words: **a rotation about an axis away from the origin equals a rotation about the origin plus a translation.** If the axis passes through the origin, $v = 0$.

A door is the everyday version. It only rotates, but a handle 0.8 m from the hinge moves at 0.8 m/s when the door turns at 1 rad/s.

**Example, in frame a.** A is still. B's hand is at $c = (0.3, 0, 0)$ m and spins in place about $z$ at 1 rad/s:

$$
\omega = (0, 0, 1), \qquad v = -\omega \times c = (0, -0.3, 0).
$$

- **At A's origin:** the velocity is $v$, so 0.3 m/s.
- **At B's hand:** $v + \omega \times c = (0, -0.3, 0) + (0, 0.3, 0) = 0$. It isn't moving, as expected.

You can also go backwards and find the axis from the twist: $\omega \times v / \|\omega\|^2 = (0.3, 0, 0)$, which is B's hand. So the $-0.3$ isn't an extra motion. It is how the twist says "the axis is 0.3 m away, at B".

**In general** B's hand also moves, so the twist of b wrt a, expressed in a, has both parts in $v$:

$$
v = \underbrace{\dot p_R}_{\text{real motion of B's hand}} - \underbrace{\omega_R \times p_R}_{\text{the rotation, seen from A's origin}} .
$$

Adding $\omega_R \times p_R$ back leaves $\dot p_R$. That is what moving the frame to B's hand does.

### 12.2 Steps 3 and 4 as one matrix

Each step is a 6×6 matrix acting on $[\omega;\, v]$, so doing one after the other means multiplying them.

**Step 3, world to a.** The usual adjoint, with $R_A^\top$ and A's position $p_A$:

$$
\mathrm{Ad}_{aW} = \begin{bmatrix} R_A^\top & 0 \\ -R_A^\top [p_A]_\times & R_A^\top \end{bmatrix}.
$$

**Step 4, read at B's hand.** $\omega$ stays the same, and $\omega \times p_R = -[p_R]_\times\, \omega$, so

$$
S = \begin{bmatrix} I & 0 \\ -[p_R]_\times & I \end{bmatrix}.
$$

**Multiply them.** Step 3 acts first, so it goes on the right:

$$
S\, \mathrm{Ad}_{aW} = \begin{bmatrix} R_A^\top & 0 \\ -[p_R]_\times R_A^\top - R_A^\top [p_A]_\times & R_A^\top \end{bmatrix}.
$$

**Simplify the bottom-left block.** Since $p_R = R_A^\top r$, the rotation can be pulled to the front: $[p_R]_\times R_A^\top = R_A^\top [r]_\times$. Then, because $r + p_A = p_B$,

$$
-R_A^\top [r]_\times - R_A^\top [p_A]_\times = -R_A^\top [r + p_A]_\times = -R_A^\top [p_B]_\times ,
$$

which gives

$$
S\, \mathrm{Ad}_{aW} = \begin{bmatrix} R_A^\top & 0 \\ -R_A^\top [p_B]_\times & R_A^\top \end{bmatrix}.
$$

**What happened.** Step 3 moves the reading point from the world origin to A (by $p_A$), and step 4 moves it from A to B (by $r$). Together that is a move from the world origin straight to B (by $p_B$). **A's position cancels, and only A's rotation is left.**

**Check against 2.3.** In terms of the hand Jacobians PyBullet gives, $J_s = [J_\omega;\; J_v + [p]_\times J_\omega]$. The linear rows become

$$
\begin{aligned}
\text{B:}\quad & -R_A^\top [p_B]_\times J_{\omega B} + R_A^\top \left(J_{vB} + [p_B]_\times J_{\omega B}\right) = R_A^\top J_{vB}, \\
\text{A:}\quad & R_A^\top [p_B]_\times J_{\omega A} - R_A^\top \left(J_{vA} + [p_A]_\times J_{\omega A}\right) = R_A^\top \left(-J_{vA} + [r]_\times J_{\omega A}\right),
\end{aligned}
$$

so the full result is the $J_R$ of 2.3, with rotations on top:

$$
J_R = \begin{bmatrix} -R_A^\top J_{\omega A} & R_A^\top J_{\omega B} \\ R_A^\top \left(-J_{vA} + [r]_\times J_{\omega A}\right) & R_A^\top J_{vB} \end{bmatrix}.
$$

### 12.3 $S$ is also an adjoint

$S$ is the adjoint from a to c, where **c is the frame with A's axes and its origin at B's hand**. The general form, for $T = (R, p)$, is

$$
\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]_\times R & R \end{bmatrix}.
$$

Going from a to c needs no rotation, because the axes are the same, so $R = I$. The position $p$ is where a's origin is as seen from c. From B's hand, A's hand is at $-p_R$, so $p = -p_R$:

$$
\mathrm{Ad}_{ca} = \begin{bmatrix} I & 0 \\ -[p_R]_\times & I \end{bmatrix} = S .
$$

So $S$ is the adjoint of a **pure translation**, and the minus sign comes from looking back from B to A.

That is also why the two steps combine into one matrix: adjoints chain like transforms do, $\mathrm{Ad}_{ca}\, \mathrm{Ad}_{aW} = \mathrm{Ad}_{cW}$. The whole construction is one change of frame, from the world to c:

$$
J_R = \mathrm{Ad}_{cW}\, [-J_{sA}\;\; J_{sB}] .
$$
