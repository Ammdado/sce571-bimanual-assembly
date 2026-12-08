# SCE571 bimanual assembly (Group 4)

Scenario 6, "one arm holds, the other inserts": two simulated Franka Panda arms in PyBullet, a peg-and-socket task, and an operator on a PS5 DualSense (or PS4) controller.

**Current state (work in progress, 2026-12-08).** The left Franka holds a square socket and the right Franka holds a square peg, both through force-limited grasp constraints.
- **Phase 3** (`run_trial.py`): each arm runs its own Cartesian impedance controller, the baseline. Report in `reports/`: in 10 teleoperated pilot trials, 6 succeeded and 4 lost a grasp.
- **Phase 4** (`run_teleop.py`, section 4 below): Lee, Chang and Jamisola's (2014) relative impedance controller with TDE and IVF, plus our shared-control layer, and the baseline as a "full teleop" mode. The Options button switches between them; a second window shows the peg hand's camera and a top view.
- **User study** (shared vs full teleop), 8 December, 14 participants: 11 finished with shared and 2 with full. Read the limitations with it: [statistics](reports/user-study/SCE571_User_Study_Statistics.pdf), data in `data/user-study/`. How to run one: section 4, "User study runs".
- **Replication:** Lee et al.'s impedance test, repeated in our scene. What was reproduced, with the numbers, and what differs: [docs/REPLICATION_STATEMENT.md](docs/REPLICATION_STATEMENT.md).
- **For the reports and the slides:** start with [docs/BRIEF_FOR_REPORT_AI.md](docs/BRIEF_FOR_REPORT_AI.md). It covers the design, the problems we hit, the results so far and what is still missing. The derivations are in [docs/shared-control-explainer.md](docs/shared-control-explainer.md).

## Files

| File | What it is |
|---|---|
| `run_trial.py` | Runs one trial: builds the scene, runs the control loop, moves the hands from the gamepad, watches the grasps, checks for success and logs the measures |
| `run_insertion.py` | Placeholder for the scripted insertion (empty for now) |
| `scripts/scene.py` | The scene: table, two Pandas at their start poses, the peg and socket, and the grasp constraints |
| `scripts/robot.py` | Panda indices and torque limits, `read_state()`, `tool_gravity()`, `force_magnitude()` |
| `scripts/controllers.py` | `impedance_torque()`: the per-arm Cartesian impedance controller and its gains |
| `scripts/teleop.py` | Gamepad rate mapping and the target clamp |
| `scripts/metrics.py` | `TrialMetrics`: insertion depth, success, contact force, socket displacement and grasp drift; `append_csv()` |
| `scripts/helper.py` | `euler2rot()` |
| `controller_test_ps5.py` | Unchanged copy of the course file: the `F710Controller` gamepad class, plus a test program |
| `two_arm_template.py` | The original single-file version (two arms holding still, no parts). Kept as a reference |
| `environment.yml` | The conda environment: the course's `franka-haptics` plus scipy |
| `pilot_results.csv` | Pilot trials with the gamepad, one row per trial. The first 10 are the ones in the Phase 3 report; the rest were recorded while filming the video or later |
| `run_teleop.py` | Phase 4 trial runner: shared control (Lee 2014 + our layer) and full teleop, switched with Options; camera window; one CSV row per trial, or an Excel file for the user study (section 4) |
| `scripts/relative.py` | Relative pose of the peg hand in the socket hand's frame, the relative Jacobian $J_R$, the placement Jacobian |
| `scripts/relative_control.py` | `RelativeTDE`: Lee's law (TDE + IVF) with a lower-priority placement task and null-space terms |
| `scripts/reference.py` | The relative references: hold, the coincide-button move, the operator's in-plane reference, the insertion aid |
| `scripts/session.py` | Both controllers, the state machine (START, PLANES, ALIGN, INSERT), buttons, mode switching, rumble force |
| `scripts/contact.py` | Peg–socket contact wrench from PyBullet's contact points |
| `scripts/hand_cameras.py` | The peg hand's camera and the top view, shown in an OpenCV window |
| `scripts/display.py` | Runs the windows in a process of their own, so drawing does not slow the trial |
| `scripts/study.py` | User study: the extra measures per run and the Excel workbook |
| `scripts/window_layout.py` | Places the 3D view and the camera window to fill the screen (Windows only) |
| `scripts/scripted_pad.py` | A fake gamepad for headless tests; its "operator" reads the true poses |
| `checks/` | Verification scripts: Jacobian, contact wrench, button move at all 25 start pairs, full teleop, hand-camera views, reach, the replication experiment |
| `docs/` | The brief for the reports, the design notes, the references (BibTeX) and figures |
| `data/` | Logged trials worth keeping. `informal_gamepad_tries_2026-12-05.csv`: one member's informal tries while the code was changing (not study data). `replication/`: the runs of the replication experiment. `user-study/`: the user study (participant numbers only) |
| `reports/` | Our reports (Phase 2, Phase 3). `user-study/`: the study's statistics, the Excel export and the script that builds them (needs pandas, scipy, openpyxl, matplotlib and xelatex, not in the course environment) |

## 1. Set up the environment (conda)

You need Miniconda, installed and initialised as in the course README (sections 1.2 and 1.3).

**If you already have `franka-haptics` from the course README**, you only need to add scipy, which the scene uses:
```
conda activate franka-haptics
conda install -c conda-forge scipy=1.16
```

**If you don't have it yet**, create it from this repo:
```
conda env create -f environment.yml
conda activate franka-haptics
```
If conda says the environment already exists, update it instead: `conda env update -f environment.yml`.

Check it:
```
python -c "import numpy, scipy, pybullet, cv2, PIL, pygame; print('ok, numpy', numpy.__version__, 'scipy', scipy.__version__)"
```
It should print `ok, numpy 1.26.0 scipy 1.16.x`, with no warning. Use scipy 1.16, not a newer version: scipy 1.17 needs numpy 1.26.4 or newer, and warns about the course's numpy 1.26.0.

**PyBullet version note.** The course README installs PyBullet with `pybullet==3.2.5`. On conda-forge that release is numbered `3.25`, so if the course line fails with "no candidates" or "not found", use:
```
conda install -c conda-forge pybullet=3.25
```

## 2. Get the code

```
git clone https://github.com/Ammdado/sce571-bimanual-assembly.git
cd sce571-bimanual-assembly
```
The repo is private: ask Ammar for access if the clone fails. To get later changes: `git pull`.

## 3. Run

Activate the environment first, and run from the repo folder. The `scripts.` imports only work from there.
```
conda activate franka-haptics
python run_trial.py --gui            # open the window; both arms hold their part still
python run_trial.py --gui --pad      # move both hands with the gamepad
python run_trial.py --seconds 5      # no window; prints how well each arm held
python run_trial.py --gui --pad --offset 10   # a pilot trial: the socket starts up to 10 mm out of line
python run_trial.py --gui --pad --offset 10 --seed 3   # repeat the same offset
python controller_test_ps5.py --list        # is the gamepad found?
python controller_test_ps5.py --duration 10 # print stick and button events for 10 s
```

Without a window, a run should end with:
```
left: hand moved 0.00 mm from start, orientation error 0.00 deg
right: hand moved 0.00 mm from start, orientation error 0.00 deg
```

**Gamepad mapping** (`--pad`), as seen from behind the robots (the default camera view):

| Input | Moves |
|---|---|
| Left stick | left hand (socket), in the table plane: up = away ($+x$), right = right ($-y$) |
| Buttons 11 / 12 (D-pad up / down on a PS4 pad) | left hand up / down |
| Right stick | right hand (peg), in the table plane, same directions |
| Buttons 3 / 0 (Triangle / Cross) | right hand up / down |

Button numbers can differ between controllers: check yours with `python controller_test_ps5.py --duration 10`. Each input sets the hand target's *velocity* (up to 0.08 m/s; 0.1 m/s in the Phase 3 pilot), and the target is never allowed more than 5 cm ahead of the hand, so pushing against an obstacle can't build up a huge force.

**Trials and measures.** Each run builds the same scene, lets both arms settle for 1 s, then starts the clock. It succeeds when the peg tip is inside the hole and at least 30 mm below the rim (`TARGET_DEPTH` in `scripts/metrics.py`) with both grasps attached. It fails when a grasp is released or at the time limit (`--seconds`, default 60). Ctrl+C ends it as "stopped", and closing the window as "ended early". To reset, run it again. Without `--offset` the peg starts lined up with the hole, so a straight push succeeds; `--offset` is what makes the operator line it up first. The measures (times in simulated seconds) are printed and appended to `--log` (default `pilot_results.csv`; `--log ""` for none). `socket_displacement_mm` includes the operator moving the holding hand, so use `peg_drift_mm` and `socket_drift_mm` to see slip in the grasp.

**In the PyBullet window:** scroll to zoom, Ctrl + left-drag to rotate the view, Ctrl + middle-drag to pan. Left-drag on an arm pulls it with a spring, so you can feel the controller's stiffness.

## 4. Phase 4: shared control and full teleop (`run_teleop.py`)

One trial has two controllers, and the **Options** button switches between them at any time:
- **shared**: Lee 2014's relative impedance controller (TDE + IVF) with our shared-control layer.
  - Square makes the robot turn and move both hands until their finger-pad planes coincide, 0.3 m apart.
  - Then you line the peg up inside that plane (two positions, one rotation) and push it in. The robot holds the other three DOF.
  - Circle turns the insertion aid on and off: it freezes the insertion axis, damps sideways motion and caps the push at about 5 N.
- **full**: the Phase 3 per-arm impedance controller. You drive all 12 DOF, and holding L2 or R2 makes that hand's inputs turn it instead of moving it.

Pull first if you ran this before 2026-12-08: the views, the sticks, the speeds and the default start cases have changed.

```
conda activate franka-haptics
python run_teleop.py --gui --pad                          # the experiment: random start tilts, starts in shared
python run_teleop.py --gui --pad --mode full --tilts 0 0  # start in full teleop, no tilt
python run_teleop.py --gui --pad --grasp-angle random     # also hold each part crooked in the fingers
python run_teleop.py --gui --pad --no-cams                # without the camera window
python run_teleop.py --script shared --tilts 45 -45 --seconds 40 --log ""   # headless test with a scripted operator
```

| Flag | Meaning |
|---|---|
| `--mode shared` / `full` | controller at the start (default `shared`) |
| `--tilts L R` or `random` | start tilt of the left and right hand about world $x$ (the camera axis), in degrees. `random` (default) draws each from −45, 0, 45, never both 0 |
| `--grasp-angle S P` or `random` | angle of the socket and of the peg in the fingers, in degrees. Default `0 0`, or `random` with `--participant`. `random` draws the socket from −15..15 and the peg from −30..30 in 15° steps |
| `--hard` | draw random cases from the original ranges: tilts to ±90°, socket to ±30°, peg to ±60° |
| `--seed N` | seed for the random draws (default: a new one, printed and logged) |
| `--seconds T` | time limit in simulated seconds (default 120) |
| `--log FILE` | CSV that gets one row per trial (default `trials.csv`, git-ignored; `""` for none). Copy rows you want to keep into `data/` |
| `--grasp-rule sustained` / `instant` | a grasp counts as lost after 20 ms over 12 N (default), or after one step as in the Phase 3 pilot |
| `--no-cams` | no camera window |
| `--axis-lines` | a line through the centre of each tool, in the top view only (off by default) |
| `--hand-cam peg` / `socket` | which hand carries the hand camera (default `peg`) |
| `--speed S` | with `--gui`: 1 = real time (default), 0.5 = half speed |
| `--participant N`, `--practice`, `--study-dir DIR` | user study runs (below) |
| `--script NAME` | a scripted pad for tests: `hold`, `coincide`, `shared`, `shared-miss`, `full` |

**Controls.** Button numbers are pygame's PS4 layout; check yours with `python controller_test_ps5.py --duration 10` and change the constants at the top of `scripts/teleop.py` if they differ.

| Input | Shared mode | Full teleop |
|---|---|---|
| Options (6) | switch to full teleop | switch to shared (starts again at START) |
| Square (2) | coincide: START or ALIGN → PLANES | nothing |
| Circle (1) | insert aid on / off: ALIGN ↔ INSERT | nothing |
| Left stick | peg hand in the common plane, relative to the socket hand: up/down along the socket hand's $x$, left/right towards / away from the socket | left hand along world $x$, $y$ |
| D-pad up / down (11, 12) | — | left hand up / down |
| Right stick | up/down: turn the peg relative to the socket about the plane's normal (both hands turn, half each). Up moves the peg's tip up in the top view | right hand along world $x$, $y$ |
| Triangle / Cross (3, 0) | — | right hand up / down |
| Hold L2 / R2 | — | that hand's inputs turn it in place about the world axes: stick up/down about $z$, left/right about $x$, D-pad or Triangle/Cross about $y$ |
| Rumble | contact force along the insertion axis | peg–socket contact force |

Full stick is 0.08 m/s in both modes, and turns at 0.32 rad/s in shared and 0.4 rad/s in full teleop. Don't change these during the study.

**Shared-mode flow:**
1. START: the hands hold where they are.
2. Square → PLANES: the button move takes 3.5 to 15 s. The sticks do nothing during it.
3. ALIGN: you line the peg up in the plane.
4. Circle → INSERT: push in.
5. Circle again goes back to ALIGN; Square in ALIGN runs the button move again.

The camera window shows the mode and state, and the console prints every transition.

**Views.** With `--gui` there are two windows: the main 3D view, and a camera window with two images.
- **Peg hand camera (top image):** on the peg hand and always turned to the socket hand, so it looks into the hole.
- **Top view (bottom image):** always in the middle plane between the hands. After the coincide button it looks straight at the common plane, and the left stick moves the peg up/down and left/right in it. It cannot show an offset along its own viewing direction.
- **The hole** is drawn with shading that gets darker with depth. This is drawing only; the physics is unchanged.
- On Windows the two windows are placed to fill the screen. Closing the camera window does not end the trial; closing the main window does.

**User study runs.**
```
python run_teleop.py --gui --pad --participant 1 --mode shared --practice   # practice run, marked as practice
python run_teleop.py --gui --pad --participant 1 --mode shared              # recorded run; repeat the line for the next one
python run_teleop.py --gui --pad --participant 1 --mode full
```
- **Trying things out?** Add `--study-dir test-study` so your runs don't mix with the 14 participants already there.
- **Where it goes:** `data/user-study/user_study.xlsx`, updated after every run. The "Data dictionary" sheet explains every column.
- **Backup:** each run is also a JSON file in `data/user-study/runs/`, and the workbook is rebuilt from those. Don't type into the workbook; work in a copy. To merge two computers, copy the JSON files into one folder.
- **Start cases** depend only on the run number, so both modes and all participants get the same ones.
- **Order:** odd participant numbers start with shared, even ones with full.
- **During a run** the Options button does nothing, so a run has one controller. Interrupted runs are kept but not counted.
- **Participants are numbers, not names.** Use the same number in the questionnaire.
- Keep every setting (cameras, axis lines, speed, start-case range) the same for all participants and both modes.

**Checks** (headless, from the repo folder): `python checks/relative_check.py`, `contact_check.py`, `shared_control_check.py` (all 25 start pairs; a few minutes), `full_teleop_check.py`, `hand_camera_check.py --tilts 45 -45 --grasp-angle 15 -30`. Results are in `docs/BRIEF_FOR_REPORT_AI.md`, section 7.

**Replication experiment** (Lee 2014's impedance test): `python checks/replication_experiment.py --sets 1 2 3 --tilts 0 0` (a few minutes per set). `checks/plot_replication.py` draws the figures and needs matplotlib, which is not in the course environment. What was reproduced and what differs: `docs/REPLICATION_STATEMENT.md`.

## 5. How the Phase 3 baseline works

**Scene** (`scripts/scene.py`). The course table (top at $z \approx 0.626$ m) with two Pandas side by side at $y = \pm 0.3$ m. Inverse kinematics puts the hands at $(0.5, \pm 0.2)$ m, 0.5 m above the table, facing each other. The physics and control step is 1/1000 s.
- **Peg:** 2 × 2 × 10 cm, 0.1 kg, held by the right hand with its centre 4 cm out from the point between the fingertips.
- **Socket:** a base plate and four 2 mm walls, 0.3 kg, held by the left hand. `CLEARANCE` (2 mm) is the gap on *each* side of the peg, so the total play is 4 mm.
- **Grasps:** fixed constraints between the hand and the part, with `maxForce` = 10 N. PyBullet applies that cap to each force axis separately (see "Known issues").

**Controller** (`scripts/controllers.py`). `impedance_torque(state, x_d, R_d, g_tool)` returns the 7 joint torques:
$$\tau = J_v^\top\big(K_p(x_d - x) - D_p v\big) + J_\omega^\top\big(-k_R\,R\,e_R - D_R\,\omega\big) + g(q) + g_{tool}(q) - B\dot q, \qquad e_R = \tfrac12\big(R_d^\top R - R^\top R_d\big)^\vee .$$
It's a spring and damper on the hand's position and orientation, mapped to the joints by the Jacobian transpose, plus:
- gravity compensation for the arm, $g(q)$;
- gravity compensation for the held part, $g_{tool}(q)$;
- a little joint damping $B$.

The result is clipped to the Panda's torque limits (87 N m for joints 1 to 4, 12 N m for joints 5 to 7).

**Held-part weight** (`tool_gravity()` in `scripts/robot.py`). PyBullet's gravity term only knows the arm's own links. The part's weight acts at its centre of mass, a distance $r$ from the hand point, so the code moves the hand's Jacobian there, $J_{v,c} = J_v - [r]_\times J_\omega$, and adds $J_{v,c}^\top(-m\vec g)$. Once a grasp is released, the term drops to zero.

**State** (`read_state(robot)`, world frame): `q`, `dq` (7 joints), `x`, `R` (hand position and orientation matrix), `J` (6×7 Jacobian, rows $[v; \omega]$), `g` (arm gravity torques) and `twist` ($[v; \omega]$).

**Checks run on 2026-11-06** (no window):

| Test | Result |
|---|---|
| Hold still for 3 s, holding both parts | Both hands 0.00 mm and 0.00° from start |
| Same, without the part's weight term | Left sags 7.36 mm ($= 0.3 \cdot 9.81/400$); right sags 2.45 mm and tilts 0.11° (the peg's 4 cm offset) |
| 30 N push on the peg for 0.2 s | The peg slides up to 363 mm out of the hand, then returns to within 0.02 mm |

## 6. PyBullet torque-control rules

These cause most "the arm does nothing" or "the arm flies away" bugs:

1. Switch off PyBullet's default joint motors before using `TORQUE_CONTROL`: `p.setJointMotorControlArray(robot, ARM, p.VELOCITY_CONTROL, forces=[0]*7)`. `load_panda()` already does this.
2. Recompute and send the torques every step, and call `p.stepSimulation()` yourself; leave real-time simulation off.
3. The Panda has 9 movable joints (arm 0 to 6, fingers 9 and 10). `calculateInverseDynamics` and `calculateJacobian` want lists of length 9; take the first 7 entries or columns for the arm.
4. Pass plain lists to PyBullet (`.tolist()` on numpy arrays).
5. An object fixed to a hand with `p.createConstraint` isn't part of the arm's model, so its weight needs its own term (`tool_gravity()`).

The PyBullet Quickstart Guide (in the course package, `doc/`) documents every `p.*` function.

## Known issues

- **The grasp slip check misses most slips.** `run_trial.py` removes a grasp when the constraint force goes over 12 N. But PyBullet caps each of the three force components at `maxForce` (10 N), so the force can reach 12 N only when two or more axes are saturated. An overload along one axis, such as the insertion push along the peg, lets the peg slide tens of centimetres with no report. The roadmap's slip flag should come from the hand-to-part pose drift instead; the drift columns in the CSV already measure it. Being fixed.
- `run_trial.py` runs about 2.6 times slower than real time in the GUI (`time.sleep(DT)` on top of the computation). `run_teleop.py` is closer: on one laptop a full scripted trial took 1.41 times real time plugged in and 1.85 on battery (2026-12-08), so plug the laptop in. Logged times are simulated time.
- Two trials at once share one processor core on Windows and both slow down. Run one at a time.
- **`run_teleop.py`, open points:**
  - The button numbers have not been confirmed on our pad.
  - The camera and screen figures in `docs/figures/` show the older views of 6 December.
  - In informal tries, operators pushed the peg in from ALIGN without the insert aid, with contact forces up to about 105 N and many lost grasps. See the brief, section 9.
- The release message says "Peg slipped!" for the socket too.
- `run_insertion.py` is still empty.

## Keeping it runnable for everyone

- Use only the packages in `environment.yml`. If you really need another one, add it there in the same commit and tell the team.
- Import only from files in this repo. No paths from your own PC.
- Before you push, run your script from the repo folder in the activated `franka-haptics` environment, with plain `python`.

## Troubleshooting

| Problem | Fix |
|---|---|
| `conda` is not recognized | Course README, section 10.1 |
| `ModuleNotFoundError: No module named 'scipy'` | `conda install -c conda-forge scipy=1.16` (section 1) |
| `ModuleNotFoundError: No module named 'scripts'` or `controller_test_ps5` | Run from the repo folder |
| `No controllers found`, or `Controller index 0 is not available` with `--pad` | Plug the controller in with a data cable (some cables only charge), then `python controller_test_ps5.py --list` |
| `numpy.core.multiarray failed to import` or `_ARRAY_API not found` | A different numpy is being picked up. Run `python -c "import numpy; print(numpy.__version__, numpy.__file__)"`. If it isn't 1.26.0 inside the conda environment (for example, it's under `AppData\Roaming\Python`), set `PYTHONNOUSERSITE=1` (PowerShell: `$env:PYTHONNOUSERSITE=1`) and run again |
| The arm shakes or explodes after you change gains | The gains are too stiff for the time step. Lower them, or shorten the step (`DT` in `scripts/scene.py`) |
