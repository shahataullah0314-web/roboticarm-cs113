#!/usr/bin/env python3
"""Measured gripper and pick-and-place test for the CS-113 arm in Gazebo.

Start the simulation first (a fresh one, so the cube is at its start position):
    ros2 launch cs113_arm_description gazebo.launch.py gui:=false rviz:=false
Then, in a second terminal with the same workspace sourced:
    python3 tools/gazebo_gripper_test.py --out gripper_test_report.json

Part 1 cycles the gripper 25 -> 0 -> 25 -> 0 mm per finger and compares /joint_states with the command.
Part 2 runs the 13-step pick-and-place and reads the cube position from Gazebo (gz model -m target_cube -p).
One JSON line is printed per step; the report contains cycles_pass, cube_lifted and cube_placed.
"""
import argparse
import json
import re
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint"]
GRIPPER_JOINTS = ["left_finger_joint", "right_finger_joint"]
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
GRIPPER_OPEN = 0.024
TOLERANCE_MM = 0.25


def cube_xyz():
    """Cube position from Gazebo, or None when the gz CLI cannot reach the simulation."""
    try:
        output = subprocess.run(["gz", "model", "-m", "target_cube", "-p"],
                                capture_output=True, text=True, timeout=30).stdout
    except (subprocess.TimeoutExpired, OSError):
        return None
    match = re.search(r"\[\s*([-0-9.e+]+)\s+([-0-9.e+]+)\s+([-0-9.e+]+)\s*\]", output.split("Pose", 1)[-1])
    if not match:
        return None
    return [round(float(value), 4) for value in match.groups()]


class GripperTest(Node):
    def __init__(self):
        super().__init__("cs113_gripper_test")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.joints = {}
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 20)

    def on_joint_states(self, message):
        self.joints.update(zip(message.name, message.position))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def fingers_mm(self):
        return [round(1000.0 * self.joints.get(name, float("nan")), 2) for name in GRIPPER_JOINTS]

    def move(self, client, names, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]
        point.velocities = [0.0] * len(names)
        point.time_from_start = Duration(sec=int(seconds), nanosec=int(round((seconds % 1.0) * 1e9)))
        goal.trajectory.points = [point]
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=15.0)
        handle = sent.result() if sent.done() else None
        if handle is None or not handle.accepted:
            return "rejected"
        timeout = 4.0 * seconds + 30.0
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done():
            handle.cancel_goal_async()
            self.spin_for(1.0)
            return "no result after %.0f s" % timeout
        return result_future.result().result.error_code


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--grasp", type=float, default=0.017, help="finger target used to grasp the cube, m (default 0.017)")
    parser.add_argument("--out", default="gripper_test_report.json", help="JSON report path")
    parser.add_argument("--skip-pick", action="store_true", help="only run the gripper cycles")
    args = parser.parse_args()

    rclpy.init()
    node = GripperTest()
    report = {"grasp_target_mm": 1000.0 * args.grasp}
    if not (node.arm.wait_for_server(timeout_sec=90.0) and node.gripper.wait_for_server(timeout_sec=30.0)):
        print("controllers not available - start gazebo.launch.py first", file=sys.stderr)
        return 2
    node.spin_for(2.0)

    cycles = []
    for target in (0.025, 0.0, 0.025, 0.0):
        code = node.move(node.gripper, GRIPPER_JOINTS, [target, target], 2.0)
        node.spin_for(1.0)
        left, right = node.fingers_mm()
        cycles.append({"target_mm": round(1000.0 * target, 1), "result": code, "left_mm": left, "right_mm": right})
        print(json.dumps(cycles[-1]), flush=True)
    report["cycles"] = cycles
    report["cycles_pass"] = all(entry["result"] == 0
                                and abs(entry["left_mm"] - entry["target_mm"]) <= TOLERANCE_MM
                                and abs(entry["right_mm"] - entry["target_mm"]) <= TOLERANCE_MM
                                for entry in cycles)

    if not args.skip_pick:
        sequence = [
            ("home", "arm", "home", 3.0),
            ("ready", "arm", "ready", 3.0),
            ("open", "gripper", GRIPPER_OPEN, 1.5),
            ("pre_grasp", "arm", "pre_grasp", 3.0),
            ("grasp", "arm", "grasp", 2.5),
            ("close_on_cube", "gripper", args.grasp, 2.0),
            ("lift", "arm", "lift", 2.5),
            ("transfer", "arm", "transfer", 3.5),
            ("place", "arm", "place", 2.5),
            ("release", "gripper", GRIPPER_OPEN, 1.5),
            ("retreat", "arm", "retreat", 2.0),
            ("home_end", "arm", "home", 3.5),
            ("close_end", "gripper", 0.0, 1.5),
        ]
        report["cube_start"] = cube_xyz()
        steps = []
        for label, kind, target, seconds in sequence:
            if kind == "arm":
                code = node.move(node.arm, ARM_JOINTS, POSES[target], seconds)
            else:
                code = node.move(node.gripper, GRIPPER_JOINTS, [target, target], seconds)
            node.spin_for(0.5)
            entry = {"step": label, "result": code}
            if kind == "arm":
                errors = [abs(node.joints.get(joint, float("nan")) - goal) for joint, goal in zip(ARM_JOINTS, POSES[target])]
                entry["max_arm_error_deg"] = round(max(errors) * 57.29578, 2)
            else:
                entry["finger_mm"] = node.fingers_mm()
            if label in ("close_on_cube", "lift", "transfer", "place", "release"):
                entry["cube"] = cube_xyz()
            steps.append(entry)
            print(json.dumps(entry), flush=True)
        report["steps"] = steps
        report["cube_end"] = cube_xyz()
        start = report["cube_start"] or [0.26, 0.0, 0.02]
        lifted = next(entry.get("cube") for entry in steps if entry["step"] == "lift")
        end = report["cube_end"]
        report["cube_lifted"] = bool(lifted and lifted[2] > start[2] + 0.02)
        report["cube_placed"] = bool(end and abs(end[0]) < 0.03 and abs(end[1] - 0.26) < 0.03 and end[2] < 0.03)

    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2)
    summary = {key: report.get(key) for key in ("cycles_pass", "cube_start", "cube_lifted", "cube_placed", "cube_end")}
    print(json.dumps(summary), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    passed = report["cycles_pass"] and (args.skip_pick or (report["cube_lifted"] and report["cube_placed"]))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
