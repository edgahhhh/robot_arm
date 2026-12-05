"""kinematics for 3DOF robot

RzRyRy robot configuration
"""

import numpy as np


def _R_x(th: float):
    """get x rotation from theta"""
    c, s = np.cos(th), np.sin(th)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def _R_z(th: float):
    """get z rotation from theta"""
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def get_T01(th1: float, L=1.0):
    """get T01

    Arguments:
        th1:
            float of the joint position in radians
        L:
            float of the z distance from reference frame to joint frame
    """
    T01 = np.zeros((4, 4), float)
    T01[:3, :3] = _R_z(th1)
    T01[:, 4] = (0, 0, L, 1)
    return T01


def get_T12(th2: float, L=1.0):
    """get T12

    Arguments:
        th2:
            float of the joint position in radians
        L:
            float of the z distance from reference frame to joint frame
    """
    T01 = np.zeros((4, 4), float)
    T01[:3, :3] = _R_x(th2)
    T01[:, 4] = (0, 0, L, 1)
    return T01


def get_T23(th3: float, L=1.0):
    """get T23

    Arguments:
        th3:
            float of the joint position in radians
        L:
            float of the z distance from reference frame to joint frame
    """
    T01 = np.zeros((4, 4), float)
    T01[:3, :3] = _R_x(th3)
    T01[:, 4] = (0, 0, L, 1)
    return T01


def forwardkin_transformation(
    th1: float, th2: float, th3: float, L1: float, L2: float, L3: float, L4: float
) -> np.ndarray:
    """calculate forward kinematics and get the homogenous transformation matrix for the configuration"""
    T01 = get_T01(th1, L1)
    T12 = get_T12(th2, L2)
    T23 = get_T23(th3, L3)
    T3ee = np.zeros((4, 4), float)
    T3ee[:3, :3] = np.eye(3)
    T3ee[:, 4] = (0, 0, L4, 1)
    return T01 @ T12 @ T23 @ T3ee


def get_end_effector_position(
    th1: float, th2: float, th3: float, L1: float, L2: float, L3: float, L4: float
) -> np.ndarray:
    """get the end effector position"""
    T = forwardkin_transformation(th1, th2, th3, L1, L2, L3, L4)
    return T[:3, 3]


def get_jacobians(
    th1: float,
    th2: float,
    th3: float,
    L1: float,
    L2: float,
    L3: float,
    L4: float,
) -> tuple[np.ndarray, np.ndarray]:
    """get the linear and angular velocity jacobians

    calculates velocity jacobain using w_i X (p_ee - p_i) for each joint

    calculates angular velcotiy jacobian with relationship for each joints rotation axis

    Returns:
        J_v:
            np array of the velocity jacobian
        J_w:
            np array of the angular velocity jacobian
    """
    T01 = get_T01(th1, L1)
    T02 = T01 @ get_T12(th2, L2)
    T03 = T02 @ get_T23(th3, L3)
    p_ee = get_end_effector_position(th1, th2, th3, L1, L2, L3, L4)

    # get angular velocities for revolute joints
    w1 = -T01[:3, 2]
    w2 = -T02[:3, 1]  # type: ignore
    w3 = -T03[:3, 0]  # type: ignore
    # get axis of primstaic joint

    p1 = T01[:3, 3]
    p2 = T02[:3, 3]
    p3 = T03[:3, 3]

    J_v = np.stack(
        [np.cross(w1, p_ee - p1), np.cross(w2, p_ee - p2), np.cross(w3, p_ee - p3)]
    ).T
    J_w = np.stack([w1, w2, w3]).T
    return J_v, J_w
