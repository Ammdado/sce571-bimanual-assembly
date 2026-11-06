import numpy as np
import pybullet as p

# Panda joint and link indices, and torque limits. Defined only here; the other modules import them.
ARM = [0, 1, 2, 3, 4, 5, 6]           # the 7 arm joints
FINGERS = [9, 10]
MOVABLE = ARM + FINGERS               # PyBullet's dynamics calls want all 9 movable joints
EE_LINK = 11                          # panda_grasptarget: the point between the fingertips
TAU_MAX = np.array([87, 87, 87, 87, 12, 12, 12.0])   # joint torque limits from panda.urdf (N m)


def read_state(robot):
    """Joint state, hand pose, Jacobian, gravity torques and hand twist for one arm."""
    states = p.getJointStates(robot, MOVABLE)
    q = [s[0] for s in states]
    dq = [s[1] for s in states]
    zeros = [0.0] * len(MOVABLE)
    hand = p.getLinkState(robot, EE_LINK, computeForwardKinematics=True)
    jac_v, jac_w = p.calculateJacobian(robot, EE_LINK, [0, 0, 0], q, dq, zeros)
    J = np.vstack([jac_v, jac_w])[:, :7]                                  # 6x7, arm columns only
    g = np.array(p.calculateInverseDynamics(robot, q, zeros, zeros))[:7]  # zero velocity and acceleration: g(q)
    dq_arm = np.array(dq[:7])
    return {
        "q": np.array(q[:7]), "dq": dq_arm,
        "x": np.array(hand[4]),                                            # hand position, world frame
        "R": np.array(p.getMatrixFromQuaternion(hand[5])).reshape(3, 3),   # hand orientation, world frame
        "J": J, "g": g,
        "twist": J @ dq_arm,                                               # [v; omega], world frame
    }

def skew(a):
    """Cross-product matrix: skew(a) @ b == np.cross(a, b)."""
    return np.array([[0.0, -a[2], a[1]],
                     [a[2], 0.0, -a[0]],
                     [-a[1], a[0], 0.0]])


def tool_gravity(s, constraint_id):
    """Joint torques that carry the weight of the object a grasp constraint holds (zero once released).

    calculateInverseDynamics only knows the arm's own links, so s["g"] misses the held object.
    Its weight m*g_vec acts at the object's centre of mass, a point r away from the hand point x.
    That point moves with v_c = v + w x r = v - [r]x w, so its Jacobian is J_vc = J_v - [r]x J_w
    (the hand Jacobian moved to the centre of mass). The object's gravity torque is the gradient of
    its potential energy -m g_vec . p_c, which is J_vc^T (-m g_vec): a force up at the centre of mass.
    """
    if constraint_id is None:
        return np.zeros(7)
    obj = p.getConstraintInfo(constraint_id)[2]                    # the constraint's child body
    m = p.getDynamicsInfo(obj, -1)[0]
    com = np.array(p.getBasePositionAndOrientation(obj)[0])       # PyBullet reports the base's centre of mass
    params = p.getPhysicsEngineParameters()
    g_vec = np.array([params["gravityAccelerationX"], params["gravityAccelerationY"], params["gravityAccelerationZ"]])
    r = com - s["x"]                                               # hand point -> centre of mass, world frame
    J_vc = s["J"][:3] - skew(r) @ s["J"][3:]
    return J_vc.T @ (-m * g_vec)


def force_magnitude(constraint_id):
    """Compute the magnitude of the force applied by a constraint."""
    if constraint_id is None:
         return 0.0
    # Get the constraint info
    constraint_forces = p.getConstraintState(constraint_id)
   # Compute the magnitude of the force vector
    force_magnitude = np.linalg.norm(constraint_forces[:3])
    return force_magnitude
