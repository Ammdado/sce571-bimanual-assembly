import pybullet as p
import pybullet_data
import numpy as np
import scripts.helper as helper
from scipy.spatial.transform import Rotation as R
from scripts.robot import ARM, FINGERS, EE_LINK      # joint and link indices are defined in robot.py

DT = 1.0 / 1000                      # physics and control step (s); PyBullet's default is 1/240


def build_scene(gui):
    p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())   # folder with plane.urdf, table/, franka_panda/
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT)
    p.loadURDF("plane.urdf")
    table = p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True)
    top = p.getAABB(table, -1)[1][2]           # tabletop height, about 0.626 m
    if gui:                                     # view from behind the robots
        p.resetDebugVisualizerCamera(cameraDistance=1.6, cameraYaw=-90, cameraPitch=-30,
                                     cameraTargetPosition=[0.4, 0, top])
    # Side by side on the back edge of the table, both facing +x.
    arms = {
        "left": load_panda([0.0, 0.3, top + 0.02], ee_pose=[0.5, 0.2, top + 0.5], ee_Rot=helper.euler2rot(np.pi/2,0,0)),
        "right": load_panda([0.0, -0.3, top + 0.02], ee_pose=[0.5, -0.2, top + 0.5], ee_Rot=helper.euler2rot(-np.pi/2, 0, 0)),
    }
    constraint_ids = {"right":attach_to_arm(arms["right"], Load_peg(arms["right"])), 
                      "left":attach_to_arm(arms["left"], load_hole(arms["left"]))}  # create peg and hole and save their ids
    
     # attach the peg to the right arm and the hole to the left arm
    return arms, constraint_ids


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
    for j, q in zip(ARM, rest_poses):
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
            restPoses=rest_poses,
            maxNumIterations=100,
            residualThreshold=1e-5
        )
        for j, q in zip(ARM, q_0):
            p.resetJointState(robot, j, q)
    for j in FINGERS:
        p.resetJointState(robot, j, 0.04)       # fingers open
    # Every joint starts with a velocity motor that fights applied torques. Switch it off on the arm so
    # TORQUE_CONTROL is the only actuation; the fingers keep a position servo.
    p.setJointMotorControlArray(robot, ARM, p.VELOCITY_CONTROL, forces=[0.0] * len(ARM))
    p.setJointMotorControlArray(robot, FINGERS, p.POSITION_CONTROL, targetPositions=[0.2, 0.2], forces=[20, 20])
    return robot



BOX_SIZE = [0.01, 0.01, 0.05] #the half of the box side lengths, if you want a box with 2x2x10 cm, use [0.01, 0.01, 0.05]
def Load_peg(arm):
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=BOX_SIZE, rgbaColor=[1, 0, 0, 1])
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=BOX_SIZE)
    pose = p.getLinkState(arm, EE_LINK)
    peg = p.createMultiBody(baseMass=0.1, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=np.add(pose[4], [0, BOX_SIZE[2]-0.01, 0]), baseOrientation=pose[5])
    return peg

# create hole with 5 walls, the hole is a square with side length 2*(BOX_SIZE[0] + CLEARANCE):
# CLEARANCE is the gap on each side of the peg, so the total play across the hole is 2*CLEARANCE
WALL_HALF_THICKNESS, WALL_HALF_HEIGHT = 0.001, 0.02
CLEARANCE = 0.002
HOLE_HALF_SIZE = BOX_SIZE[0] + CLEARANCE
def load_hole(arm):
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

    pose = p.getLinkState(arm, EE_LINK)
    hole = p.createMultiBody(baseMass=0.3, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=pose[4], baseOrientation=pose[5])
    return hole

    
# attach an object to the end effector of the arm with a fixed constraint
def attach_to_arm(arm, Obj):
    """Attach an object (peg or hole) to the arm's end effector with a fixed constraint."""
    pose = p.getLinkState(arm, EE_LINK)
    if p.getDynamicsInfo(Obj, linkIndex=-1)[0] < 0.2:
        offset = BOX_SIZE[2] - 0.01
    else:
        offset = 0.0
    constraint_id = p.createConstraint(
    parentBodyUniqueId=arm,
    parentLinkIndex=EE_LINK,
    childBodyUniqueId=Obj,
    childLinkIndex=-1, # -1 refers to the base of the tool
    jointType=p.JOINT_FIXED,
    jointAxis=[0, 0, 0],
    parentFramePosition=[0, 0, offset], # Offset relative to the end-effector frame
    childFramePosition=[0, 0, 0]   # Offset relative to the tool base frame
    )

    max_holding_force = 10.0  # in Newtons

    # Apply the dynamic physics properties
    p.changeConstraint(constraint_id, maxForce=max_holding_force, )
    
    return constraint_id


