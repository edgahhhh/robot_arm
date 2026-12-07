"""control module"""

import numpy as np

from robot_control import kinematics
from robot_control.geometry import (
    polyline_points_at_distance,
    ring_index,
    vectorized_point_line_distance,
)


class PControllerParams:
    """parameters for proportional controller"""

    def __init__(self, kp: float, output_limits: tuple[float, float]):
        """return proportional controller params"""
        self._kp = kp
        assert output_limits[1] > output_limits[0]
        self._output_limits = output_limits

    @property
    def kp(self) -> float:
        """getter for kp"""
        return self._kp

    @kp.setter
    def kp(self, kp: float) -> None:
        """setter for kp"""
        self._kp = kp

    @property
    def output_limits(self) -> tuple[float, float]:
        """getter for output limits"""
        return self._output_limits

    @output_limits.setter
    def output_limits(self, output_limits: tuple[float, float]) -> None:
        """setter for output limits"""
        assert output_limits[1] > output_limits[0]
        self._output_limits = output_limits


def SimplePController(
    control_command: float, control_measurement: float, params: PControllerParams
):
    """simple proportional controller"""
    return np.clip(
        (control_command - control_measurement) * params.kp,
        params.output_limits[0],
        params.output_limits[1],
    )


class RobotArmControllerParams:
    """struct for robot arm controller params"""

    def __init__(self):
        self.base_joint_ctrl_params: PControllerParams
        self.arm1_joint_ctrl_params: PControllerParams
        self.arm2_joint_ctrl_params: PControllerParams
        self.lookahead_distance: float
        self.states = ["stopped", "running", "complete"]
        self.l: tuple[float, float, float, float]  # dimenstions of links in robot !


# what comes out of the controller that the node commands to the robot
class RobotArmControllerOutput:
    """struct for robot arm controller outputs"""

    def __init__(
        self,
        base_joint_velocity: float,
        arm1_joint_velocity: float,
        arm2_joint_velocity: float,
    ):
        self.base_joint_velocity = base_joint_velocity
        self.arm1_joint_velocity = arm1_joint_velocity
        self.arm2_joint_velocity = arm2_joint_velocity


# what i want the action to communicate to node requesting a trajectory
class RobotArmControllerState:
    """struct for the robot arm controller state"""

    def __init__(self):
        self.idx: int  # where we are in the trajectory
        self.state: str


class RobotArmControllerMeasurements:
    """struct for the robot arm controller measurements"""

    def __init__(self, th1: float, th2: float, th3: float):
        self.th1 = th1
        self.th2 = th2
        self.th3 = th3


# module that node creates at each action to track a trajectory
class RobotArmController:
    """robot arm controller"""

    def __init__(self, params: RobotArmControllerParams, path: np.ndarray):
        """create a robot arm controller to follow a given trajectory"""
        this_path = path.squeeze()
        assert this_path.ndim == 2, "path must be 2D"
        assert this_path.shape[1], "path must be nx3"

        self.path = this_path
        self.params = params
        self.measurements = None
        self._x = None
        self._idx = 0

    def command(self) -> RobotArmControllerOutput:
        # find vector to the point that we want to track
        l, self._idx, _ = simple_vector_to_trajectory(
            self.path, self.x, self.params.lookahead_distance
        )
        th0 = np.array([0.0, 0.0, 0.0])
        th_cmd = kinematics.inverse_kinematics(
            l,
            th0,
            self.params.l[0],
            self.params.l[1],
            self.params.l[2],
            self.params.l[3],
        )

        dth1 = SimplePController(
            th_cmd[0], self.measurements.th1, self.params.base_joint_ctrl_params
        )
        dth2 = SimplePController(
            th_cmd[1], self.measurements.th2, self.params.arm1_joint_ctrl_params
        )
        dth3 = SimplePController(
            th_cmd[2], self.measurements.th3, self.params.arm2_joint_ctrl_params
        )

        return RobotArmControllerOutput(dth1, dth2, dth3)

    def update_state(self, measurements: RobotArmControllerMeasurements):
        """update the state of the robot"""
        self.measurements = measurements
        self._x = kinematics.get_end_effector_position(
            measurements.th1,
            measurements.th2,
            measurements.th3,
            self.params.l[0],
            self.params.l[1],
            self.params.l[2],
            self.params.l[3],
        )

    @property
    def x(self) -> np.ndarray:
        """get position of the end effector"""
        return self._x

    @property
    def idx(self) -> int:
        """current segment index in path follower"""
        return self._idx


def simple_vector_to_trajectory(
    path: np.ndarray, p0: np.ndarray, lookahead_distance: float
) -> np.ndarray:
    """simplified version of vector to trajectory with no segment projecting and not trakcing from current location

    Returns:
        vector_to_traj:
            the vector from the aircraft frame to the trajectory at the lookahead distance
        idx:
            the index of the tail of the index which the nearest point on the trajectory lies on
        nearest_pt:
            the nearest point on the trajectory in the same frame as `self._path`
    """
    path = path.copy().squeeze()
    assert path.shape[1] == 3

    p0 = p0.copy().squeeze()
    assert p0.shape - -(3,)

    traj = path - p0
    x = np.zeros((3,))
    r, _, idx = vectorized_point_line_distance(x, traj)

    r_len = np.linalg.norm(r)
    if r_len > 1e-6:
        traj_vector = r / r_len * lookahead_distance
    else:
        while np.linalg.norm(ring_index(traj, idx + 1)) < lookahead_distance:
            idx += 1
            traj_vector = polyline_points_at_distance(
                np.vstack((ring_index(traj, idx), ring_index(traj, idx + 1))),
                x,
                lookahead_distance,
            )[0]
            # not sure if this will work with the polyline version, may need the og recursive one but i hate recursion in python...
    return np.squeeze(traj_vector), idx, (r + p0.squeeze())
