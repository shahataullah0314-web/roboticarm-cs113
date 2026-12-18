#!/usr/bin/env python3
"""Pick-and-place demo for the CS-113 arm.

Works with gazebo.launch.py, gazebo_classic.launch.py and mock_control.launch.py:
    ros2 run cs113_arm_description arm_demo.py --ros-args -p use_sim_time:=true    (Gazebo)
    ros2 run cs113_arm_description arm_demo.py                                      (mock hardware)

The arm picks the 40 mm cube at x = 0.26 m in front of the robot and puts it down at y = 0.26 m (left).
All poses and the joint-space paths between them were checked offline against the joint limits,
self-collision, the base and the floor.

Every step is checked: the demo stops with exit code 1 when a controller rejects or aborts a goal.
In Gazebo (use_sim_time:=true) it also reads /joint_states after closing on the cube and stops when
the pads did not stop on the cube (nothing grasped). Mock hardware has no cube, so that check is
off there; override with -p check_grasp:=true or -p check_grasp:=false.
"""
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint"]
GRIPPER_JOINTS = ["left_finger_joint", "right_finger_joint"]

# joint positions in radians: [waist, shoulder, elbow, wrist_pitch, wrist_roll]
POSES = {
    "home": [0.0000, 0.0000, 0.0000, 0.0000, 0.0000],
    "ready": [0.0000, 0.3491, 1.0472, 1.3963, 0.0000],
    "pre_grasp": [0.0000, 1.1367, 1.3367, 0.6682, 0.0000],
    "grasp": [0.0000, 1.4983, 1.1230, 0.5203, 0.0000],
    "lift": [0.0000, 1.0950, 1.3463, 0.7003, 0.0000],
    "transfer": [1.5708, 1.0950, 1.3463, 0.7003, 0.0000],
    "place": [1.5708, 1.4882, 1.1319, 0.5215, 0.0000],
    "retreat": [1.5708, 1.0950, 1.3463, 0.7003, 0.0000],
}
GRIPPER_OPEN = 0.024   # m per finger (48 mm between the pads)
GRIPPER_GRASP = 0.017  # m per finger: 3 mm inside the 40 mm cube, so the pads squeeze it
GRIPPER_CLOSE = 0.0    # fully closed, nothing between the pads
CUBE_WIDTH = 0.040     # m
GRASP_WINDOW = 0.004   # m: on a good grasp the pads stop within 4 mm of the cube width

SEQUENCE = [
    ("arm", "home", 3.0),
    ("arm", "ready", 3.0),
    ("gripper", GRIPPER_OPEN, 1.5),
    ("arm", "pre_grasp", 3.0),
    ("arm", "grasp", 2.5),
    ("grasp", GRIPPER_GRASP, 2.0),
    ("arm", "lift", 2.5),
    ("arm", "transfer", 3.5),
    ("arm", "place", 2.5),
    ("gripper", GRIPPER_OPEN, 1.5),
    ("arm", "retreat", 2.0),
    ("arm", "home", 3.5),
    ("gripper", GRIPPER_CLOSE, 1.5),
]

ERROR_NAMES = {
    -1: "INVALID_GOAL",
    -2: "INVALID_JOINTS",
    -3: "OLD_HEADER_TIMESTAMP",
    -4: "PATH_TOLERANCE_VIOLATED",
    -5: "GOAL_TOLERANCE_VIOLATED",
}


class ArmDemo(Node):
    def __init__(self):
        super().__init__("cs113_arm_demo")
        self.declare_parameter("check_grasp", "auto", ParameterDescriptor(dynamic_typing=True))
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.joint_positions = {}
        self.joint_updates = 0
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)

    def on_joint_states(self, message):
        self.joint_positions.update(zip(message.name, message.position))
        self.joint_updates += 1

    def grasp_check_enabled(self):
        value = self.get_parameter("check_grasp").value
        if isinstance(value, str):
            if value.lower() == "auto":
                return bool(self.get_parameter("use_sim_time").value)
            return value.lower() in ("true", "1", "yes")
        return bool(value)

    def fresh_joint_positions(self, timeout=2.0):
        """Wait for two new /joint_states messages so the reading is taken after the motion."""
        start = self.joint_updates
        deadline = time.monotonic() + timeout
        while self.joint_updates < start + 2 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.joint_updates == start:
            return None
        return dict(self.joint_positions)

    def send(self, client, joints, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]
        point.velocities = [0.0] * len(joints)
        point.time_from_start = Duration(sec=int(seconds), nanosec=int(round((seconds % 1.0) * 1e9)))
        goal.trajectory.points = [point]

        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=30.0)
        handle = sent.result() if sent.done() else None
        if handle is None or not handle.accepted:
            self.get_logger().error("the controller rejected the trajectory goal")
            return False

        timeout = 5.0 * seconds + 30.0
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done, timeout_sec=timeout)
        if not done.done():
            self.get_logger().error("no result from the controller after %.0f s - is the simulation paused?" % timeout)
            handle.cancel_goal_async()
            return False
        result = done.result().result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            name = ERROR_NAMES.get(result.error_code, "error")
            self.get_logger().error("controller reported %s (%d) %s" % (name, result.error_code, result.error_string))
            return False
        return True

    def verify_grasp(self):
        positions = self.fresh_joint_positions()
        check = self.grasp_check_enabled()
        if positions is None or not all(joint in positions for joint in GRIPPER_JOINTS):
            if check:
                self.get_logger().error("no /joint_states received - cannot confirm the grasp")
                return False
            return True
        opening = positions["left_finger_joint"] + positions["right_finger_joint"]
        if not check:
            self.get_logger().info("pads at %.1f mm (grasp check off - mock hardware has no cube)" % (1000.0 * opening))
            return True
        if abs(opening - CUBE_WIDTH) <= GRASP_WINDOW:
            self.get_logger().info("cube grasped: pads stopped at %.1f mm" % (1000.0 * opening))
            return True
        if opening < CUBE_WIDTH:
            self.get_logger().error(
                "nothing grasped: pads closed to %.1f mm, the cube is 40 mm - is it at x = 0.26 m?" % (1000.0 * opening))
        else:
            self.get_logger().error("gripper did not close: pads still %.1f mm apart" % (1000.0 * opening))
        return False

    def run(self):
        for client, name in ((self.arm, "arm_controller"), (self.gripper, "gripper_controller")):
            self.get_logger().info("waiting for %s ..." % name)
            if not client.wait_for_server(timeout_sec=60.0):
                self.get_logger().error("%s is not running - start a launch file with controllers first" % name)
                return 1
        total = len(SEQUENCE)
        for number, (kind, target, seconds) in enumerate(SEQUENCE, start=1):
            if kind == "arm":
                self.get_logger().info("[%d/%d] arm -> %s" % (number, total, target))
                ok = self.send(self.arm, ARM_JOINTS, POSES[target], seconds)
            elif kind == "grasp":
                self.get_logger().info("[%d/%d] gripper -> grasp (closing to %.0f mm)" % (number, total, 2000.0 * target))
                ok = self.send(self.gripper, GRIPPER_JOINTS, [target, target], seconds) and self.verify_grasp()
            else:
                self.get_logger().info("[%d/%d] gripper -> %.0f mm opening" % (number, total, 2000.0 * target))
                ok = self.send(self.gripper, GRIPPER_JOINTS, [target, target], seconds)
            if not ok:
                self.get_logger().error("demo stopped at step %d of %d" % (number, total))
                return 1
        self.get_logger().info("demo finished: all %d steps succeeded" % total)
        return 0


def main():
    rclpy.init(args=sys.argv)
    node = ArmDemo()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        node.get_logger().info("stopped by the user")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
