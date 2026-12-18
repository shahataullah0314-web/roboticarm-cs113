#!/usr/bin/env python3
"""Pick-and-place demo for the CS-113 arm.

Works with gazebo.launch.py, gazebo_classic.launch.py and mock_control.launch.py:
    ros2 run cs113_arm_description arm_demo.py --ros-args -p use_sim_time:=true    (Gazebo)
    ros2 run cs113_arm_description arm_demo.py                                      (mock hardware)

The arm picks the 40 mm cube at x = 0.26 m in front of the robot and puts it down at y = 0.26 m (left).
All poses and the joint-space paths between them were checked offline against the joint limits,
self-collision, the base and the floor.
"""
import sys

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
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
GRIPPER_CLOSE = 0.0    # fully closed; the cube stops the fingers at about 0.020

SEQUENCE = [
    ("arm", "home", 3.0),
    ("arm", "ready", 3.0),
    ("gripper", GRIPPER_OPEN, 1.5),
    ("arm", "pre_grasp", 3.0),
    ("arm", "grasp", 2.5),
    ("gripper", GRIPPER_CLOSE, 2.0),
    ("arm", "lift", 2.5),
    ("arm", "transfer", 3.5),
    ("arm", "place", 2.5),
    ("gripper", GRIPPER_OPEN, 1.5),
    ("arm", "retreat", 2.0),
    ("arm", "home", 3.5),
    ("gripper", GRIPPER_CLOSE, 1.5),
]


class ArmDemo(Node):
    def __init__(self):
        super().__init__("cs113_arm_demo")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

    def send(self, client, joints, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]
        point.velocities = [0.0] * len(joints)
        point.time_from_start = Duration(sec=int(seconds), nanosec=int(round((seconds % 1.0) * 1e9)))
        goal.trajectory.points = [point]
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        handle = sent.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("trajectory goal was rejected")
            return False
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done)
        result = done.result()
        if result is None:
            self.get_logger().error("no result from the controller")
            return False
        if result.result.error_code != 0:
            self.get_logger().warn("controller reported error %d: %s" % (result.result.error_code, result.result.error_string))
        return True

    def run(self):
        for client, name in ((self.arm, "arm_controller"), (self.gripper, "gripper_controller")):
            self.get_logger().info("waiting for %s ..." % name)
            if not client.wait_for_server(timeout_sec=60.0):
                self.get_logger().error("%s is not running - start a launch file with controllers first" % name)
                return 1
        for kind, target, seconds in SEQUENCE:
            if kind == "arm":
                self.get_logger().info("arm -> %s" % target)
                ok = self.send(self.arm, ARM_JOINTS, POSES[target], seconds)
            else:
                self.get_logger().info("gripper -> %.0f mm opening" % (2000.0 * target))
                ok = self.send(self.gripper, GRIPPER_JOINTS, [target, target], seconds)
            if not ok:
                return 1
        self.get_logger().info("demo finished")
        return 0


def main():
    rclpy.init(args=sys.argv)
    node = ArmDemo()
    try:
        code = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
