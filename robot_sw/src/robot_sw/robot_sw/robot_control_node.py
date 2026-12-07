"""robot control node"""

from __future__ import annotations

import numpy as np
import rclpy
import robot_control.control as ctrl
from custom_action_interfaces.action import FollowPath
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Header


class RobotControlNode(Node):
    """robot control node

    node that can control a 3dof robot arm in an RRR configuration (rz, rx, rx)


    """

    def __init__(
        self,
        node_name,
        *,
        context=None,
        cli_args=None,
        namespace=None,
        use_global_arguments=True,
        enable_rosout=True,
        start_parameter_services=True,
        parameter_overrides=None,
        allow_undeclared_parameters=False,
        automatically_declare_parameters_from_overrides=False,
        enable_logger_service=False,
        io: SimpleIO | None = None,
    ):
        super().__init__(
            node_name,
            context=context,
            cli_args=cli_args,
            namespace=namespace,
            use_global_arguments=use_global_arguments,
            enable_rosout=enable_rosout,
            start_parameter_services=start_parameter_services,
            parameter_overrides=parameter_overrides,
            allow_undeclared_parameters=allow_undeclared_parameters,
            automatically_declare_parameters_from_overrides=automatically_declare_parameters_from_overrides,
            enable_logger_service=enable_logger_service,
        )
        if not isinstance(io, SimpleIO):
            raise TypeError()

        self.start_publishers()
        # load other stuff
        self._io = io
        self._params = {
            "l1": 1.0,
            "l2": 2.0,
            "l3": 3.0,
            "l4": 4.0,
            "tau1": 0.5,
            "tau2": 0.5,
            "tau3": 0.5,
            "th1_lim": (-np.pi, np.pi),
            "th2_lim": (-np.pi, np.pi),
            "th3_lim": (-np.pi, np.pi),
            "dth1_lim": (-np.pi, np.pi),
            "dth2_lim": (-np.pi, np.pi),
            "dth3_lim": (-np.pi, np.pi),
            "lookahead_distance": 1.0,
        }
        self.declare_and_load_params()

        self._action_server = ActionServer(
            self,
            FollowPath,
            "follow_path",
            execute_callback=self.action_execute_callback,
            cancel_callback=self.cancel_callback,
            goal_callback=self.action_goal_callback,
        )

        self.start_subscriptions()

        self.__post_set_param_callback_handle = self.add_post_set_parameters_callback(
            self.param_update_callback
        )

    def action_goal_callback(self, goal_request):
        return GoalResponse.ACCEPT if not self._io.is_busy else False

    def cancal_callback(self, goal_andle):
        self.get_logger().info("Got CANCEL")
        self._io.stop_controller()
        return CancelResponse.ACCEPT

    def action_execute_callback(self, goal_handle):
        self.get_logger().info("executing action")
        feedback_msg = FollowPath.Feedack()
        _pose_header = Header()
        _pose_header.frame_id = "robot_local"

        rate = self.create_rate(10.0)

        path: Path = goal_handle.request.path
        path_array = np.array([[p.point.x, p.point.y, p.point.z] for p in path.poses])
        self._io.set_path(path_array)

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()

            # calculate distance to end of the path
            x = self._io.ctrl.x
            distance_to_end = np.linalg.norm(self._io.ctrl.path[-1] - x)

            if distance_to_end <= 1e-3:
                break

            ctrl_out = self._io.get_comand()

            self.base_joint_velocity_publisher.publish(
                msg=Float64(data=ctrl_out.base_joint_velocity)
            )
            self.arm1_joint_velocity_publisher.publish(
                msg=Float64(data=ctrl_out.arm1_joint_velocity)
            )
            self.arm2_joint_velocity_publisher.publish(
                msg=Float64(data=ctrl_out.arm2_joint_velocity)
            )

            feedback_msg.current_pose = PoseStamped()
            feedback_msg.current_pose.header = _pose_header
            feedback_msg.current_pose.header.stamp = self.get_clock().now().to_msg()
            feedback_msg.current_pose.pose.position.x = x[0]
            feedback_msg.current_pose.pose.position.x = x[1]
            feedback_msg.current_pose.pose.position.x = x[2]
            feedback_msg.distance_remaining = distance_to_end
            feedback_msg.current_segment_index = self._io.ctrl.idx
            goal_handle.publish_feedback(feedback_msg)

            rate.sleep()

        goal_handle.succeed()
        result = FollowPath.Result()
        result.final_position = x
        result.success = True
        return result

    def declare_and_load_params(self):
        """declare and load parameters"""

        self.declare_parameters("robot", self._params.items())
        self._update_all_params()

    def _update_all_params(self):
        """hacky way to do this all in once places"""

        self._io.params.base_joint_ctrl_params.kp = 1 / float(self._params.get("tau1"))
        self._io.params.arm1_joint_ctrl_params.kp = 1 / float(self._params.get("tau2"))
        self._io.params.arm2_joint_ctrl_params.kp = 1 / float(self._params.get("tau3"))

        self._io.params.base_joint_ctrl_params.output_limits = tuple(
            self._params.get("dth1_lim")
        )
        self._io.params.arm1_joint_ctrl_params.output_limits = tuple(
            self._params.get("dth2_lim")
        )
        self._io.params.arm2_joint_ctrl_params.output_limits = tuple(
            self._params.get("dth3_lim")
        )

        self._io.params.lookahead_distance = float(
            self._params.get("lookahead_distance")
        )
        self._io.params.l = tuple(
            float(self._params.get("l1")),
            float(self._params.get("l2")),
            float(self._params.get("l3")),
            float(self._params.get("l4")),
        )

    def param_update_callback(self, params: list):
        for p in params:
            if p.name in self._params:
                if isinstance(self._params[p.name], float):
                    self._params[p.name] = float(p.value)
                else:
                    self._params[p.name] = tuple(float(p.value[0]), float(p.value[1]))
        self._update_all_params()

    def start_publishers(self):
        """start publishers"""
        self.base_joint_velocity_publisher = self.create_publisher(
            Float64, "robot/setpoint/base_velocity", 10
        )
        self.arm1_joint_velocity_publisher = self.create_publisher(
            Float64, "robot/setpoint/arm1_velocity", 10
        )
        self.arm2_joint_velocity_publisher = self.create_publisher(
            Float64, "robot/setpoint/arm2_velocity", 10
        )

    def start_subscriptions(self):
        """create subscriptions"""
        self._base_state_sub = self.create_subscription(
            JointState,
            "robot/joints/base_state",
            self._base_state_cb,
            qos_profile_sensor_data,
        )
        self._arm1_state_sub = self.create_subscription(
            JointState,
            "robot/joints/arm1_state",
            self._arm1_state_cb,
            qos_profile_sensor_data,
        )
        self._arm2_state_sub = self.create_subscription(
            JointState,
            "robot/joints/arm2_state",
            self._arm2_state_cb,
            qos_profile_sensor_data,
        )

    def _base_state_cb(self, msg: JointState):
        self._io.measurements.th1 = np.sum(np.array(msg.position, float))

    def _arm1_state_cb(self, msg: JointState):
        self._io.measurements.th2 = np.sum(np.array(msg.position, float))

    def _arm2_state_cb(self, msg: JointState):
        self._io.measurements.th3 = np.sum(np.array(msg.position, float))


class SimpleIO:
    """simple io to hanlde stuff between controller and node"""

    def __init__(self, node: RobotControlNode):
        self._node = node
        self.measurements = ctrl.RobotArmControllerMeasurements()
        self.params = ctrl.RobotArmControllerParams()
        self.ctrl: ctrl.RobotArmController

        self._path: np.ndarray

        self.is_busy = False

    def set_path(self, path):
        """set a path in the controller"""
        self._path = path
        self.ctrl = ctrl.RobotArmController(self.params, path)

    def get_comand(self) -> ctrl.RobotArmControllerOutput:
        """execute controller and get a command"""
        if not self.is_busy:
            self._node.get_logger().warning(
                "Controller stopped, please start controller up again before trying to run"
            )
            return

        self.ctrl.update_state()
        return self.ctrl.command()

    def stop_controller(self) -> None:
        self.is_busy = False

    def start_controller(self) -> None:
        self.is_busy = True


def main(*args):
    """main function call"""
    rclpy.init(args)

    node = RobotControlNode("robot_control_node")

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


# run from command line
if __name__ == "__main__":
    import sys

    main(sys.argv)
