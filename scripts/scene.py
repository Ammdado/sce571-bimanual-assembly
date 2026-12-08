import pybullet as p
import pybullet_data
import numpy as np
import scripts.helper as helper
from scipy.spatial.transform import Rotation as R
from scripts.robot import ARM, FINGERS, EE_LINK      # joint and link indices are defined in robot.py

DT = 1.0 / 1000                      # physics and control step (s); PyBullet's default is 1/240


TILTS = (-90, -45, 0, 45, 90)        # start tilts about the camera axis (world x) tested in the experiment (deg)
GRASP_ANGLES = (-30, -15, 0, 15, 30) # socket's angle theta in the finger pad plane, about the hand's y axis (deg)
PEG_GRASP_ANGLES = tuple(range(-60, 61, 15))   # the peg's angle theta, -60..60 in 15 deg steps (user's choice, 2026-12-05).
# The in-plane turn the operator needs is theta_socket + theta_peg. Up to +-90 deg it passed at all 25 tilt pairs; at
# -105 deg (e.g. socket -30, peg -75) one forearm (joint 5) reached its limit at 3-4 tilt pairs. So -60..60 here.

# What run_teleop.py draws from by default since 2026-12-08: the first participants could not finish the cases above
# within the 120 s limit. --hard draws from the full ranges.
EASY_TILTS, EASY_GRASP_ANGLES, EASY_PEG_GRASP_ANGLES = (-45, 0, 45), (-15, 0, 15), (-30, -15, 0, 15, 30)


def rot_x(deg):
    return R.from_euler("x", deg, degrees=True).as_matrix()


def rot_y(deg):
    return R.from_euler("y", deg, degrees=True).as_matrix()


def set_view():
    """What the operator sees in the PyBullet window: no side panels or camera previews, shadows on, and the camera."""
    for flag in (p.COV_ENABLE_GUI, p.COV_ENABLE_RGB_BUFFER_PREVIEW, p.COV_ENABLE_DEPTH_BUFFER_PREVIEW,
                 p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW):
        p.configureDebugVisualizer(flag, 0)
    p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)      # on again 2026-12-08: operators could not see the hole
    # Finer shadows: the map covers 4 m instead of 10 m, so one of its pixels is 0.5 mm instead of 2.4 mm.
    p.configureDebugVisualizer(shadowMapResolution=8192, shadowMapWorldSize=4)
    # From behind the robots, looking down on the hands. 2026-12-08 (user's request): 20 % closer, zoomed in another
    # 20 % and tilted 10 % further down than the view of 2026-12-05 (target (0.40, 0, 0.77), distance 1.0, pitch
    # -53.2). It now aims at the hands: at the old aim point the closer camera lost them at the top of the screen.
    # The hands after the coincide button are 0.46 m from the camera (0.69 m before), so 1.5 times as large.
    p.resetDebugVisualizerCamera(cameraDistance=0.52, cameraYaw=-90, cameraPitch=-58.5, cameraTargetPosition=[0.38, 0, 1.10])


def load_display_scene(bases):
    """The same objects for the display process (scripts/display.py): shown, never simulated.
    bases: {"left"/"right": (position, quaternion)} of the arms. Returns (robots, peg, socket)."""
    p.connect(p.GUI)
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
    set_view()
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")
    p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True)
    robots = {n: p.loadURDF("franka_panda/panda.urdf", *base, useFixedBase=True) for n, base in bases.items()}
    peg = p.createMultiBody(0, -1, p.createVisualShape(p.GEOM_BOX, halfExtents=BOX_SIZE, rgbaColor=[1, 0, 0, 1]))
    shades = hole_shading()
    n = len(shades)
    socket = p.createMultiBody(0, -1, socket_shapes()[1], linkMasses=[0] * n, linkCollisionShapeIndices=[-1] * n,
                               linkVisualShapeIndices=shades, linkPositions=[[0, 0, 0]] * n, linkOrientations=[[0, 0, 0, 1]] * n,
                               linkInertialFramePositions=[[0, 0, 0]] * n, linkInertialFrameOrientations=[[0, 0, 0, 1]] * n,
                               linkParentIndices=[0] * n, linkJointTypes=[p.JOINT_FIXED] * n, linkJointAxis=[[0, 0, 1]] * n)
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
    return robots, peg, socket


def build_scene(gui, tilts=(0.0, 0.0), grasp_angles=(0.0, 0.0)):
    """Plane, table, two Frankas, the socket in the left hand and the peg in the right hand.

    tilts: start tilt of the (left, right) hand about world x, the camera axis, in degrees (explainer 7.2).
    grasp_angles: angle theta of the (socket, peg) in its hand's finger pad plane, about the hand's y axis,
    in degrees (explainer 7.3). Only the operator can see it; the controller never reads it.
    """
    p.connect(p.GUI if gui else p.DIRECT)
    if gui:
        # Don't draw while the scene is built: the start-pose IK resets the joints many times, which showed in the
        # window as the arms jumping around (2026-12-05). Drawing is switched back on at the end of this function.
        p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
        set_view()
    p.setAdditionalSearchPath(pybullet_data.getDataPath())   # folder with plane.urdf, table/, franka_panda/
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT)
    p.loadURDF("plane.urdf")
    table = p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True)
    top = p.getAABB(table, -1)[1][2]           # tabletop height, about 0.626 m
    # Side by side on the back edge of the table, both facing +x. A tilt turns the hand in place about world x.
    arms = {
        "left": load_panda([0.0, 0.3, top + 0.02], ee_pose=[0.5, 0.2, top + 0.5],
                           ee_Rot=rot_x(tilts[0]) @ helper.euler2rot(np.pi/2, 0, 0)),
        "right": load_panda([0.0, -0.3, top + 0.02], ee_pose=[0.5, -0.2, top + 0.5],
                            ee_Rot=rot_x(tilts[1]) @ helper.euler2rot(-np.pi/2, 0, 0)),
    }
    constraint_ids = {"right": attach_to_arm(arms["right"], Load_peg(arms["right"], grasp_angles[1]), grasp_angles[1]),
                      "left": attach_to_arm(arms["left"], load_hole(arms["left"], grasp_angles[0]), grasp_angles[0])}

     # attach the peg to the right arm and the hole to the left arm
    if gui:
        p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
    return arms, constraint_ids


# Natural postures for a hand pointing straight up at the start (left -90 deg, right +90 deg): elbow out to the
# side, away from the other arm, at least 0.66 rad from every joint limit. Found 2026-12-05 by an IK search from
# 300 random seeds (only 8 reached the pose at all, all with the wrist turned about 2 rad); the earlier random
# search picked postures with the base turned about 130 deg, which looked contorted. load_panda tries these first.
NATURAL_SEEDS = ([0.79, 0.68, -0.90, -2.27, -2.18, 0.64, 1.63],     # left arm, hand up
                 [-0.89, 0.79, 1.02, -2.26, 2.04, 0.74, -0.13])     # right arm, hand up


def load_panda(base_pos, base_yaw=0.0,ee_pose = None, ee_Rot=None):
    robot = p.loadURDF("franka_panda/panda.urdf", base_pos, p.getQuaternionFromEuler([0, 0, base_yaw]),
                       useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
   # Explicit natural rest poses configuration (forces elbows down and clean wrists)
    rest_poses = [0.0, -0.6, 0.0, -2.0, 0.0, 1.57, 0.78]
    
    # Explicit physical joint boundaries for standard Franka Panda
    lower_limits = [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]
    upper_limits = [2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]
    
    # Building ranges manually to avoid empty slots
    joint_ranges = [5.79, 3.52, 5.79, 3.00, 5.79, 3.77, 5.79]

    # PyBullet only uses the null-space terms when every list has one entry per movable joint
    # (9 for the Panda: 7 arm + 2 fingers). With 7 entries it silently ignores them, and the
    # IK can return a backward-bent elbow outside the joint limits. So add the two finger joints.
    finger_open = [0.04, 0.04]
    lower_limits += [0.0, 0.0]
    upper_limits += finger_open
    joint_ranges += finger_open
    rest_poses += finger_open

    # The IK starts from the current joint state, and a freshly loaded URDF sits at q = 0
    # (arm straight up, a singular pose). Start from the rest pose instead, then re-run
    # the IK a few times from its own answer to tighten the solution.
    def solve(rest):
        for j, q in zip(ARM, rest):
            p.resetJointState(robot, j, q)
        for _ in range(20):
            q_0 = p.calculateInverseKinematics(
                robot,
                EE_LINK,
                ee_pose,
                R.from_matrix(ee_Rot).as_quat(),
                lowerLimits=lower_limits,
                upperLimits=upper_limits,
                jointRanges=joint_ranges,
                restPoses=rest,
                maxNumIterations=100,
                residualThreshold=1e-5
            )
            for j, q in zip(ARM, q_0):
                p.resetJointState(robot, j, q)
        q = np.array([p.getJointState(robot, j)[0] for j in ARM])
        ls = p.getLinkState(robot, EE_LINK, computeForwardKinematics=True)
        reached = (np.linalg.norm(np.array(ls[4]) - ee_pose) < 1e-3 and np.linalg.norm(
            R.from_matrix(np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3).T @ ee_Rot).as_rotvec()) < 0.01)
        margin = float(np.min(np.minimum(q - lower_limits[:7], np.array(upper_limits[:7]) - q)))
        return q, reached, margin

    q_best, reached, margin = solve(rest_poses)
    # 2026-12-05: for a hand pointing straight up (start tilt -90 deg left / +90 deg right) the default seed lands on
    # a contorted solution with joint 2 exactly at its limit, and torque control (TDE in particular) then pushes
    # against the limit. If the solution is within 0.3 rad of a limit (the controller's joint-limit buffer), try the
    # natural postures above, then seeded random rest poses, and keep the first reaching solution that is 0.3 rad
    # clear with the elbow out to the side, else the one with the most margin. Other start poses are unchanged
    # (their margins are 0.77 rad or more).
    if margin < 0.3 or not reached:
        rng = np.random.default_rng(0)
        seeds = [list(s) for s in NATURAL_SEEDS] + [
            list(rng.uniform(np.array(lower_limits[:7]) + 0.3, np.array(upper_limits[:7]) - 0.3)) for _ in range(40)]
        for seed in seeds:
            q, ok, m = solve(seed + finger_open)
            elbow_out = abs(p.getLinkState(robot, 3, computeForwardKinematics=True)[4][1]) > abs(base_pos[1])
            if ok and m >= 0.3 and elbow_out:
                q_best, reached, margin = q, ok, m
                break
            if ok and (m > margin or not reached):
                q_best, reached, margin = q, ok, m
        for j, q in zip(ARM, q_best):
            p.resetJointState(robot, j, q)
    for j in FINGERS:
        p.resetJointState(robot, j, 0.04)       # fingers open
    # Every joint starts with a velocity motor that fights applied torques. Switch it off on the arm so
    # TORQUE_CONTROL is the only actuation; the fingers keep a position servo.
    p.setJointMotorControlArray(robot, ARM, p.VELOCITY_CONTROL, forces=[0.0] * len(ARM))
    p.setJointMotorControlArray(robot, FINGERS, p.POSITION_CONTROL, targetPositions=[0.2, 0.2], forces=[20, 20])
    return robot



BOX_SIZE = [0.01, 0.01, 0.05] #the half of the box side lengths, if you want a box with 2x2x10 cm, use [0.01, 0.01, 0.05]
PEG_OFFSET = BOX_SIZE[2] - 0.01      # peg centre sits this far out along the tool axis from the grasp point (m)


def grasp_frame(offset, grasp_angle=0.0):
    """Where a held part sits in its hand's EE frame: rotated by grasp_angle (deg) about the hand's y axis
    (in the pad plane), with its centre `offset` out along its own axis, so the axis passes through the grasp point."""
    Rg = rot_y(grasp_angle)
    return Rg @ np.array([0.0, 0.0, offset]), Rg


def pose_in_hand(arm, offset, grasp_angle=0.0):
    """World position and quaternion of a part held at grasp_frame(offset, grasp_angle)."""
    ls = p.getLinkState(arm, EE_LINK, computeForwardKinematics=True)
    R_hand = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
    pos, Rg = grasp_frame(offset, grasp_angle)
    return np.array(ls[4]) + R_hand @ pos, R.from_matrix(R_hand @ Rg).as_quat()


def Load_peg(arm, grasp_angle=0.0):
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=BOX_SIZE, rgbaColor=[1, 0, 0, 1])
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=BOX_SIZE)
    # Spawn where the grasp holds it: offset along the hand's own z (2026-12-05 fix; it used a world-axis
    # offset [0, 0.04, 0], right only at the default start pose).
    pos, quat = pose_in_hand(arm, PEG_OFFSET, grasp_angle)
    peg = p.createMultiBody(baseMass=0.1, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=pos, baseOrientation=quat)
    return peg

# create hole with 5 walls, the hole is a square with side length 2*(BOX_SIZE[0] + CLEARANCE):
# CLEARANCE is the gap on each side of the peg, so the total play across the hole is 2*CLEARANCE
WALL_HALF_THICKNESS, WALL_HALF_HEIGHT = 0.001, 0.02
CLEARANCE = 0.002
HOLE_HALF_SIZE = BOX_SIZE[0] + CLEARANCE
def load_hole(arm, grasp_angle=0.0):
    col, vis = socket_shapes()
    pos, quat = pose_in_hand(arm, 0.0, grasp_angle)
    hole = p.createMultiBody(baseMass=0.3, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=pos, baseOrientation=quat)
    return hole


def socket_shapes():
    """Collision and visual shapes of the socket: a base plate and four walls; the hole opens along its +z."""
    # [[base],[front],[back],[right],[left]]
    sizes = [[HOLE_HALF_SIZE+WALL_HALF_THICKNESS*2,HOLE_HALF_SIZE+WALL_HALF_THICKNESS*2,WALL_HALF_THICKNESS],
             [WALL_HALF_THICKNESS,HOLE_HALF_SIZE+WALL_HALF_THICKNESS*2,WALL_HALF_HEIGHT],
             [WALL_HALF_THICKNESS,HOLE_HALF_SIZE+WALL_HALF_THICKNESS*2,WALL_HALF_HEIGHT],
             [HOLE_HALF_SIZE,WALL_HALF_THICKNESS,WALL_HALF_HEIGHT],
             [HOLE_HALF_SIZE,WALL_HALF_THICKNESS,WALL_HALF_HEIGHT]]
    
    locations = [[0,0,-WALL_HALF_THICKNESS],
                 [HOLE_HALF_SIZE+WALL_HALF_THICKNESS,0,WALL_HALF_HEIGHT],
                 [-HOLE_HALF_SIZE-WALL_HALF_THICKNESS,0,WALL_HALF_HEIGHT],
                 [0, HOLE_HALF_SIZE+WALL_HALF_THICKNESS, WALL_HALF_HEIGHT],
                 [0, -HOLE_HALF_SIZE-WALL_HALF_THICKNESS, WALL_HALF_HEIGHT]]

    col = p.createCollisionShapeArray([p.GEOM_BOX]*len(sizes), halfExtents=sizes, collisionFramePositions=locations)
    vis = p.createVisualShapeArray([p.GEOM_BOX]*len(sizes), halfExtents=sizes, visualFramePositions=locations, rgbaColors=[[0, 1, 0, 1]]*len(sizes))
    return col, vis


HOLE_SHADES = 8           # display only: steps of shading down the inside of the hole


def hole_shading():
    """Display only (2026-12-08: operators could not see the hole). PyBullet lights the inside of the hole as brightly
    as the outside, so this lines it with thin green strips that get darker towards the bottom, as in a real hole.
    Returns one visual shape per shade. Nothing in the physics changes."""
    t, w, h = 0.0002, HOLE_HALF_SIZE, WALL_HALF_HEIGHT / HOLE_SHADES
    color = lambda depth: [0.0, 0.80 - 0.35 * depth, 0.0, 1.0]             # depth 0 at the opening, 1 at the bottom
    shapes = [p.createVisualShape(p.GEOM_BOX, halfExtents=[w, w, t], rgbaColor=color(1.0), visualFramePosition=[0, 0, t])]
    for i in range(HOLE_SHADES):
        z = (2 * i + 1) * h
        sizes, places = [], []
        for s in (-1, 1):
            sizes += [[t, w, h], [w, t, h]]
            places += [[s * (w - t), 0, z], [0, s * (w - t), z]]
        shapes.append(p.createVisualShapeArray([p.GEOM_BOX] * 4, halfExtents=sizes, visualFramePositions=places,
                                               rgbaColors=[color(1 - (i + 0.5) / HOLE_SHADES)] * 4))
    return shapes


# attach an object to the end effector of the arm with a fixed constraint
def attach_to_arm(arm, Obj, grasp_angle=0.0):
    """Attach an object (peg or hole) to the arm's end effector with a fixed constraint.

    grasp_angle: the part's angle theta in the pad plane, about the hand's y axis (deg); 0 = along the hand's z.
    """
    if p.getDynamicsInfo(Obj, linkIndex=-1)[0] < 0.2:
        offset = PEG_OFFSET
    else:
        offset = 0.0
    pos, Rg = grasp_frame(offset, grasp_angle)
    constraint_id = p.createConstraint(
    parentBodyUniqueId=arm,
    parentLinkIndex=EE_LINK,
    childBodyUniqueId=Obj,
    childLinkIndex=-1, # -1 refers to the base of the tool
    jointType=p.JOINT_FIXED,
    jointAxis=[0, 0, 0],
    parentFramePosition=pos.tolist(),   # Offset relative to the end-effector frame
    childFramePosition=[0, 0, 0],       # Offset relative to the tool base frame
    parentFrameOrientation=R.from_matrix(Rg).as_quat().tolist(),   # the part's angle theta in the pad plane
    )

    max_holding_force = 10.0  # in Newtons

    # Apply the dynamic physics properties
    p.changeConstraint(constraint_id, maxForce=max_holding_force, )
    
    return constraint_id


