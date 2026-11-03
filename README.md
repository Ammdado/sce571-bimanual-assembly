# SCE571 bimanual assembly (Group 4)

Scenario 6, "one arm holds, the other inserts": two simulated Franka Panda arms in PyBullet, a peg-and-socket task, and an operator on a PS5 DualSense (or PS4) controller.

What is here now is a **starting template**: two Frankas on the course table, both under torque control, each holding its pose with a Cartesian impedance controller. With a gamepad, you can move the right hand. The socket, peg, grasps, logger and Lee's controller build on top of it.

## Files

| File | What it is |
|---|---|
| `two_arm_template.py` | The two-arm scene, the controller and the control loop |
| `controller_test_ps5.py` | Unchanged copy of the course file: the `F710Controller` gamepad class, plus a test program |
| `environment.yml` | The conda environment, the same as the course's `franka-haptics` |

## 1. Set up the environment (conda)

You need Miniconda, installed and initialised as in the course README (sections 1.2 and 1.3).

**If you already set up `franka-haptics` from the course README**, there is nothing to install. Go to step 2.

**Otherwise**, create it from this repo:
```
conda env create -f environment.yml
conda activate franka-haptics
```
If conda says the environment already exists, update it instead: `conda env update -f environment.yml`.

Check it:
```
python -c "import numpy, pybullet, cv2, PIL, pygame; print('ok, numpy', numpy.__version__)"
```
It should print `ok, numpy 1.26.0`.

**PyBullet version note.** The course README installs PyBullet with `pybullet==3.2.5`. On conda-forge that release is numbered `3.25`, so if the course line fails with "no candidates" or "not found", use:
```
conda install -c conda-forge pybullet=3.25
```

## 2. Get the code

```
git clone https://github.com/Ammdado/sce571-bimanual-assembly.git
cd sce571-bimanual-assembly
```
The repo is private: ask Ammar for access if the clone fails.

## 3. Run

Always activate the environment first, and run from the repo folder:
```
conda activate franka-haptics
python two_arm_template.py --gui            # open the window and watch both arms hold their pose
python two_arm_template.py --gui --pad      # move the right hand with the gamepad
python two_arm_template.py --seconds 5      # no window; prints how well each arm held
python controller_test_ps5.py --list        # is the gamepad found?
python controller_test_ps5.py --duration 10 # print stick and button events for 10 s
```

Without a window, a run should end with lines like:
```
left: hand moved 0.00 mm from start, orientation error 0.00 deg
right: hand moved 0.00 mm from start, orientation error 0.00 deg
```

**Gamepad mapping** (`--pad`), as seen from behind the robots (the default camera view):

| Input | Right hand moves |
|---|---|
| Left stick up / down | away from you / towards you ($\pm x$) |
| Left stick left / right | left / right ($\pm y$) |
| Right stick up / down | up / down ($\pm z$) |

The stick sets the hand target's *velocity* (up to 0.1 m/s), and the target is never allowed more than 5 cm ahead of the hand, so pushing against an obstacle can't build up a huge force.

**In the PyBullet window:** scroll to zoom, Ctrl + left-drag to rotate the view, Ctrl + middle-drag to pan. Left-drag on an arm pulls it with a spring, so you can feel the controller's stiffness.

## 4. How the template works

The file has three numbered sections, each meant to be edited:

1. **SCENE**: `build_scene()` loads the floor, the course table (top at $z \approx 0.626$ m) and two Pandas side by side at $y = \pm 0.3$ m, facing $+x$. `load_panda()` switches each arm to torque control.
2. **CONTROLLER**: `impedance_torque(state, x_d, R_d)` returns the 7 joint torques:
   $$\tau = J_v^\top\big(K_p(x_d - x) - D_p v\big) + J_\omega^\top\big(-k_R\,R\,e_R - D_R\,\omega\big) + g(q) - B\dot q, \qquad e_R = \tfrac12\big(R_d^\top R - R^\top R_d\big)^\vee .$$
   It is a spring and damper on the hand's position and orientation, mapped to the joints by the Jacobian transpose, plus gravity compensation $g(q)$ and a little joint damping $B$. The result is clipped to the Panda's torque limits (87 N m for joints 1 to 4, 12 N m for joints 5 to 7).
3. **LOOP AND GAMEPAD**: each step (1/240 s) reads both arms' states, updates the right target from the stick, computes and applies the torques, and steps the physics.

`read_state(robot)` gives everything a controller needs, in the world frame: `q`, `dq` (7 joints), `x`, `R` (hand position and orientation matrix), `J` (6×7 Jacobian, rows $[v; \omega]$), `g` (gravity torques) and `twist` ($[v; \omega]$).

Tests run without the window on 2026-11-03:

| Test | Result |
|---|---|
| Hold still | Both hands stay put |
| Target moved 5 cm forward and 5 cm up | Error 5 mm after 0.5 s, 0.08 mm after 4 s |
| 20 N push on the hand for 0.1 s | Back within 0.1 mm after 1 s |
| Gravity compensation removed | Hand sags 139 mm |

## 5. PyBullet torque-control rules

These cause most "the arm does nothing" or "the arm flies away" bugs:

1. Switch off PyBullet's default joint motors before using `TORQUE_CONTROL`: `p.setJointMotorControlArray(robot, ARM, p.VELOCITY_CONTROL, forces=[0]*7)`. `load_panda()` already does this.
2. Recompute and send the torques every step, and call `p.stepSimulation()` yourself; leave real-time simulation off.
3. The Panda has 9 movable joints (arm 0 to 6, fingers 9 and 10). `calculateInverseDynamics` and `calculateJacobian` want lists of length 9; take the first 7 entries or columns for the arm.
4. Pass plain lists to PyBullet (`.tolist()` on numpy arrays).
5. An object fixed to a hand with `p.createConstraint` isn't part of the arm's model, so its weight isn't compensated: the hand sags by about its weight divided by the stiffness.

The PyBullet Quickstart Guide (in the course package, `doc/`) documents every `p.*` function.

## Keeping it runnable for everyone

- Use only the course packages (numpy, pybullet, opencv, pillow, pygame). If you really need another one, add it to `environment.yml` in the same commit and tell the team.
- Import only from files in this repo. No paths from your own PC.
- Before you push, run your script in the activated `franka-haptics` environment with plain `python`.

## Troubleshooting

| Problem | Fix |
|---|---|
| `conda` is not recognized | Course README, section 10.1 |
| `No controllers found`, or `Controller index 0 is not available` with `--pad` | Plug the controller in with a data cable (some cables only charge), then `python controller_test_ps5.py --list` |
| `numpy.core.multiarray failed to import` or `_ARRAY_API not found` | A different numpy is being picked up. Run `python -c "import numpy; print(numpy.__version__, numpy.__file__)"`. If it isn't 1.26.0 inside the conda environment (for example, it's under `AppData\Roaming\Python`), set `PYTHONNOUSERSITE=1` (PowerShell: `$env:PYTHONNOUSERSITE=1`) and run again |
| `ModuleNotFoundError: controller_test_ps5` | Run from the repo folder, where `controller_test_ps5.py` is |
| The arm shakes or explodes after you change gains | The gains are too stiff for the 1/240 s step. Lower them, or shorten the step (`DT`) |
