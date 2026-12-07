"""kinematics for 3DOF robot

RzRyRy robot configuration
"""

import numpy as np


def _wrap(a):
    """wrap angle(s) to [-pi, pi)"""
    return (a + np.pi) % (2 * np.pi) - np.pi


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


def inverse_kinematics(
    p: np.ndarray,
    th0: np.ndarray,
    L1: float,
    L2: float,
    L3: float,
    L4: float,
    tol: float = 1e-9,
) -> np.ndarray:
    """compute inverse kinematics for robot
    finds the joint positions that will get end effector in the desired position
    (end effector orientation is ignored)

    There are up to 4 solutions (elbow up/down, and base turned toward or away
    from the target). The one closest to th0 is returned.

    Arguments:
        p:
            np array [x y z] of the desired end effector position in the inertial ref frame
        th0:
            np array [th1, th2, th3] of the initial guess for the joint positions
        L1, L2, L3, L4:
            link lengths, same meaning as in forwardkin_transformation

    Returns:
        np array [th1, th2, th3] in radians, wrapped to [-pi, pi)

    Raises:
        ValueError if the target is out of reach
    """
    x, y, z = map(float, p)
    th0 = np.asarray(th0, float)
    a, b = L3, L4

    h = z - L1 - L2  # height above the shoulder joint
    r = np.hypot(x, y)  # horizontal distance from the base axis

    # base angle; undefined when the target is on the base axis, so keep the guess
    th1_base = th0[0] if r < tol else np.arctan2(x, -y)

    candidates = []
    # rho = +r (arm reaches toward the target) or rho = -r (base turned 180 deg)
    for rho, th1 in ((r, th1_base), (-r, th1_base + np.pi)):
        c3 = (rho**2 + h**2 - a**2 - b**2) / (2 * a * b)
        if abs(c3) > 1 + tol:
            continue
        c3 = np.clip(c3, -1.0, 1.0)
        for s3 in (np.sqrt(1 - c3**2), -np.sqrt(1 - c3**2)):  # elbow up / down
            th3 = np.arctan2(s3, c3)
            th2 = np.arctan2(rho, h) - np.arctan2(b * s3, a + b * c3)
            candidates.append(_wrap(np.array([th1, th2, th3])))

    if not candidates:
        raise ValueError(f"target {p} is out of reach")

    # pick the solution closest to the initial guess (wrap-aware)
    # (filter candidates by your joint limits here if you have them)
    costs = [np.linalg.norm(_wrap(c - th0)) for c in candidates]
    return candidates[int(np.argmin(costs))]
