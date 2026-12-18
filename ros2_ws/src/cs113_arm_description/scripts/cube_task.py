#!/usr/bin/env python3
"""Find the cube in Gazebo, pick it up and drop it at any reachable point.

    ros2 run cs113_arm_description cube_task.py where           # print where the cube is
    ros2 run cs113_arm_description cube_task.py pick            # pick the cube where it is now
    ros2 run cs113_arm_description cube_task.py pick X Y        # pick at X Y (metres)
    ros2 run cs113_arm_description cube_task.py place X Y       # carry the held cube to X Y and drop it
    ros2 run cs113_arm_description cube_task.py home            # arm straight up, gripper closed

X and Y are world coordinates in metres; the robot axis is at 0, 0, x points forward and y to the left.
The arm reaches a cube on the floor 0.22 to 0.30 m from its axis, in any direction.
Requires gazebo.launch.py (the cube position comes from `gz model -m target_cube -p`).
"""
import math
import re
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint"]
GRIPPER_JOINTS = ["left_finger_joint", "right_finger_joint"]

# kinematics of the CS-113 arm (URDF joint origins, metres)
SHOULDER_HEIGHT = 0.08 + 0.16            # floor to shoulder axis
UPPER_ARM = 0.1907                       # shoulder to elbow
FOREARM = 0.1404                         # elbow to wrist pitch
TOOL = 0.048 + 0.052                     # wrist pitch to tool point (between the finger pads)
LIMITS = [(-0.523599, 1.919862), (-0.174533, 1.570796), (-1.570796, 1.570796)]  # shoulder, elbow, wrist pitch

REACH_MIN, REACH_MAX = 0.22, 0.30        # cube centre distance from the robot axis (m)
CUBE_HALF = 0.02                         # 40 mm cube
GRASP_ABOVE_CENTRE = 0.012               # tool point above the cube centre when gripping
PLACE_CLEARANCE = 0.002                  # cube bottom above the floor when it is released
APPROACH_HIGHEST, APPROACH_LOWEST = 0.11, 0.075
CARRY_RADIUS, CARRY_HEIGHT = 0.26, 0.12  # vertical gripper, cube held well above the floor
READY = [0.3491, 1.0472, 1.3963]         # high pose used to turn the waist safely
GRIPPER_OPEN, GRIPPER_GRASP = 0.024, 0.017
CUBE_WIDTH, GRASP_WINDOW = 0.040, 0.004


def arm_ik(radius, height):
    """Shoulder, elbow and wrist pitch that put the tool point at (radius, height) pointing straight down."""
    a, b = radius, height + TOOL - SHOULDER_HEIGHT
    cosine = (a * a + b * b - UPPER_ARM ** 2 - FOREARM ** 2) / (2.0 * UPPER_ARM * FOREARM)
    if not -1.0 <= cosine <= 1.0:
        return None
    elbow = math.acos(cosine)
    shoulder = math.atan2(a, b) - math.atan2(FOREARM * math.sin(elbow), UPPER_ARM + FOREARM * math.cos(elbow))
    wrist = math.pi - shoulder - elbow
    solution = [shoulder, elbow, wrist]
    if all(low - 1e-9 <= value <= high + 1e-9 for value, (low, high) in zip(solution, LIMITS)):
        return solution
    return None


def approach_height(radius, lowest):
    """Highest approach height up to 11 cm that the arm reaches at this radius."""
    height = APPROACH_HIGHEST
    while height >= lowest - 1e-9:
        if arm_ik(radius, height):
            return height
        height -= 0.005
    return None


def wrap_quarter_turn(angle):
    """Equivalent angle in [-45, 45) degrees: a square cube looks the same every 90 degrees."""
    return (angle + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0


def cube_pose():
    """(x, y, z, yaw) of the cube from Gazebo, or None."""
    try:
        output = subprocess.run(["gz", "model", "-m", "target_cube", "-p"],
                                capture_output=True, text=True, timeout=30).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    numbers = re.findall(r"\[\s*([-0-9.e+]+)\s+([-0-9.e+]+)\s+([-0-9.e+]+)\s*\]", output.split("Pose", 1)[-1])
    if len(numbers) < 2:
        return None
    x, y, z = (float(value) for value in numbers[0])
    yaw = float(numbers[1][2])
    return x, y, z, yaw


class CubeTask(Node):
    def __init__(self):
        super().__init__("cs113_cube_task")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.joints = {}
        self.updates = 0
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)

    def on_joint_states(self, message):
        self.joints.update(zip(message.name, message.position))
        self.updates += 1

    def say(self, message):
        print(message, flush=True)

    def wait_ready(self):
        for client, name in ((self.arm, "arm_controller"), (self.gripper, "gripper_controller")):
            if not client.wait_for_server(timeout_sec=30.0):
                self.say("ERROR: %s is not running - start gazebo.launch.py first" % name)
                return False
        deadline = time.monotonic() + 10.0
        while not all(joint in self.joints for joint in ARM_JOINTS + GRIPPER_JOINTS) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return all(joint in self.joints for joint in ARM_JOINTS + GRIPPER_JOINTS)

    def fresh(self):
        start = self.updates
        deadline = time.monotonic() + 2.0
        while self.updates < start + 2 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

    def arm_now(self):
        return [self.joints[joint] for joint in ARM_JOINTS]

    def gap(self):
        self.fresh()
        return self.joints["left_finger_joint"] + self.joints["right_finger_joint"]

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
            self.say("ERROR: the controller rejected the motion")
            return False
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done, timeout_sec=5.0 * seconds + 30.0)
        if not done.done():
            self.say("ERROR: no answer from the controller - is the simulation paused?")
            return False
        result = done.result().result
        if result.error_code != 0:
            self.say("ERROR: controller reported %d %s" % (result.error_code, result.error_string))
            return False
        return True

    def move_arm(self, target):
        self.fresh()
        largest = max(abs(goal - now) for goal, now in zip(target, self.arm_now()))
        seconds = min(4.0, max(1.0, largest / 0.6))
        return self.send(self.arm, ARM_JOINTS, target, seconds)

    def move_gripper(self, opening):
        return self.send(self.gripper, GRIPPER_JOINTS, [opening, opening], 1.5)

    def turn_waist_safely(self, waist, roll):
        """Lift to the high ready pose at the current waist angle, then turn the waist."""
        current = self.arm_now()
        return (self.move_arm([current[0]] + READY + [current[4]])
                and self.move_arm([waist] + READY + [roll]))

    def holding(self):
        return abs(self.gap() - CUBE_WIDTH) <= GRASP_WINDOW

    def pick(self, x, y, z, yaw):
        radius, waist = math.hypot(x, y), math.atan2(y, x)
        grasp_height = z + GRASP_ABOVE_CENTRE
        grasp = arm_ik(radius, grasp_height)
        above = approach_height(radius, max(APPROACH_LOWEST, grasp_height + 0.04))
        if not REACH_MIN <= radius <= REACH_MAX or grasp is None or above is None:
            self.say("ERROR: (%.3f, %.3f) is %.3f m from the robot; it can pick between %.2f and %.2f m"
                     % (x, y, radius, REACH_MIN, REACH_MAX))
            return False
        roll = wrap_quarter_turn(waist - yaw)
        self.say("Moving to the cube at x = %.3f m, y = %.3f m ..." % (tidy(x), tidy(y)))
        steps = [
            lambda: self.move_gripper(GRIPPER_OPEN),
            lambda: self.turn_waist_safely(waist, roll),
            lambda: self.move_arm([waist] + arm_ik(radius, above) + [roll]),
            lambda: self.move_arm([waist] + grasp + [roll]),
            lambda: self.move_gripper(GRIPPER_GRASP),
        ]
        if not all(step() for step in steps):
            return False
        width = self.gap()
        if abs(width - CUBE_WIDTH) > GRASP_WINDOW:
            self.say("ERROR: nothing grasped (fingers at %.1f mm) - is the cube at that position?" % (1000.0 * width))
            self.move_gripper(GRIPPER_OPEN)
            self.move_arm([waist] + arm_ik(radius, above) + [roll])
            return False
        lifted = (self.move_arm([waist] + arm_ik(radius, above) + [roll])
                  and self.move_arm([waist] + arm_ik(CARRY_RADIUS, CARRY_HEIGHT) + [roll]))
        if lifted:
            self.say("Cube grasped (fingers at %.1f mm) and lifted." % (1000.0 * width))
        return lifted

    def place(self, x, y):
        radius, waist = math.hypot(x, y), math.atan2(y, x)
        place_height = CUBE_HALF + PLACE_CLEARANCE + GRASP_ABOVE_CENTRE
        drop = arm_ik(radius, place_height)
        above = approach_height(radius, max(APPROACH_LOWEST, place_height + 0.04))
        if not REACH_MIN <= radius <= REACH_MAX or drop is None or above is None:
            self.say("ERROR: (%.3f, %.3f) is %.3f m from the robot; it can drop between %.2f and %.2f m"
                     % (x, y, radius, REACH_MIN, REACH_MAX))
            return False
        if not self.holding():
            self.say("ERROR: the gripper is not holding the cube - run 'pick' first")
            return False
        roll = self.arm_now()[4]
        self.say("Carrying the cube to x = %.3f m, y = %.3f m ..." % (tidy(x), tidy(y)))
        steps = [
            lambda: self.move_arm([self.arm_now()[0]] + arm_ik(CARRY_RADIUS, CARRY_HEIGHT) + [roll]),
            lambda: self.move_arm([waist] + arm_ik(CARRY_RADIUS, CARRY_HEIGHT) + [roll]),
            lambda: self.move_arm([waist] + arm_ik(radius, above) + [roll]),
            lambda: self.move_arm([waist] + drop + [roll]),
            lambda: self.move_gripper(GRIPPER_OPEN),
            lambda: self.move_arm([waist] + arm_ik(radius, above) + [roll]),
            lambda: self.go_home(),
        ]
        if not all(step() for step in steps):
            return False
        pose = cube_pose()
        if pose:
            self.say("Dropped here: cube at x = %.3f m, y = %.3f m (asked for %.3f, %.3f)."
                     % (tidy(pose[0]), tidy(pose[1]), tidy(x), tidy(y)))
        return True

    def go_home(self):
        current = self.arm_now()
        return (self.move_arm([current[0]] + READY + [current[4]])
                and self.move_arm([0.0, 0.0, 0.0, 0.0, 0.0])
                and self.move_gripper(0.0))


def tidy(value, digits=3):
    """Round for printing without showing -0.000."""
    value = round(value, digits)
    return 0.0 if value == 0 else value


def describe(pose):
    x, y, z, yaw = (tidy(value) for value in pose)
    radius = math.hypot(x, y)
    reachable = REACH_MIN <= radius <= REACH_MAX
    reach = "reachable" if reachable else "OUT OF REACH (%.2f to %.2f m)" % (REACH_MIN, REACH_MAX)
    print("Cube at x = %.3f m, y = %.3f m, z = %.3f m, turned %.0f deg; %.3f m from the robot: %s"
          % (x, y, z, tidy(math.degrees(yaw), 0), radius, reach))
    if reachable:
        print("Pick it with:  ros2 run cs113_arm_description cube_task.py pick %.3f %.3f" % (x, y))
    else:
        print("Move the cube %.2f to %.2f m from the robot in Gazebo, then run 'where' again." % (REACH_MIN, REACH_MAX))


def numbers(values, count, usage):
    try:
        parsed = [float(value) for value in values]
    except ValueError:
        parsed = []
    if len(parsed) != count:
        print(usage)
        sys.exit(2)
    return parsed


def main():
    args = remove_ros_args(sys.argv)[1:]
    command = args[0].lower() if args else ""
    if command not in ("where", "pick", "place", "home"):
        print(__doc__)
        return 2
    pose = cube_pose()
    if command == "where":
        if pose is None:
            print("ERROR: cannot read the cube from Gazebo - is gazebo.launch.py running?")
            return 1
        describe(pose)
        return 0
    rclpy.init(args=sys.argv)
    node = CubeTask()
    try:
        if not node.wait_ready():
            return 1
        if command == "pick":
            if len(args) == 1:
                if pose is None:
                    node.say("ERROR: cannot read the cube from Gazebo - give X Y: pick X Y")
                    return 1
                x, y, z, yaw = pose
            else:
                x, y = numbers(args[1:], 2, "usage: cube_task.py pick [X Y]")
                near = pose is not None and math.hypot(pose[0] - x, pose[1] - y) < 0.03
                z, yaw = (pose[2], pose[3]) if near else (CUBE_HALF, 0.0)
            ok = node.pick(x, y, z, yaw)
            if ok:
                node.say("Now drop it with:  ros2 run cs113_arm_description cube_task.py place X Y   "
                         "(X Y in metres, %.2f to %.2f m from the robot)" % (REACH_MIN, REACH_MAX))
        elif command == "place":
            x, y = numbers(args[1:], 2, "usage: cube_task.py place X Y")
            ok = node.place(x, y)
        else:
            ok = node.go_home()
        return 0 if ok else 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
