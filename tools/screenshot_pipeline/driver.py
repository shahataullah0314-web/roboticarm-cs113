#!/usr/bin/env python3
"""Screenshot driver for the CS-113 Gazebo + RViz2 session (runs inside WSL)."""
import json, math, os, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

OUT = sys.argv[1]
XTOOL = "/tmp/cs113_work/wsl/xtool.py"
ARM = ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint"]
GRIP = ["left_finger_joint", "right_finger_joint"]
POSES = {
    "home": [0.0, 0.0, 0.0, 0.0, 0.0],
    "ready": [0.0, 0.3491, 1.0472, 1.3963, 0.0],
    "pre_grasp": [0.0, 1.1367, 1.3367, 0.6682, 0.0],
    "grasp": [0.0, 1.4983, 1.1230, 0.5203, 0.0],
    "lift": [0.0, 1.0950, 1.3463, 0.7003, 0.0],
    "transfer": [1.5708, 1.0950, 1.3463, 0.7003, 0.0],
    "place": [1.5708, 1.4882, 1.1319, 0.5215, 0.0],
    "retreat": [1.5708, 1.0950, 1.3463, 0.7003, 0.0],
    "showcase": [-0.7854, 0.35, 0.70, 0.60, 0.9],
}
GALLERY_POSES = ["home", "ready", "pre_grasp", "transfer", "showcase"]
GZ_CAMERAS = [(35, 25, 1.25), (65, 20, 1.2), (95, 18, 1.2), (125, 22, 1.25), (160, 25, 1.3), (200, 20, 1.25),
              (235, 28, 1.2), (270, 18, 1.2), (305, 24, 1.25), (340, 30, 1.3), (20, 50, 1.35), (210, 55, 1.35)]
RVIZ_YAWS = [math.radians(a) for a in range(0, 360, 30)]
TARGET = (0.12, 0.0, 0.22)
OPEN, CLOSED = 0.024, 0.0
SEQUENCE = [("arm", "home", 3.0), ("arm", "ready", 3.0), ("gripper", OPEN, 1.5), ("arm", "pre_grasp", 3.0),
            ("arm", "grasp", 2.5), ("gripper", CLOSED, 2.0), ("arm", "lift", 2.5), ("arm", "transfer", 3.5),
            ("arm", "place", 2.5), ("gripper", OPEN, 1.5), ("arm", "retreat", 2.0), ("arm", "home", 3.5),
            ("gripper", CLOSED, 1.5)]


def log(*parts):
    print(time.strftime("%H:%M:%S"), *parts, flush=True)


class Driver(Node):
    def __init__(self):
        super().__init__("cs113_screenshot_driver",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.broadcaster = TransformBroadcaster(self)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.view_yaw = 0.0
        self.joints = {}
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_timer(0.05, self.broadcast)
        self.records = []

    def on_joints(self, msg):
        self.joints.update(dict(zip(msg.name, msg.position)))

    def broadcast(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = "cs113_view"
        t.transform.translation.x = 0.08
        t.transform.translation.z = 0.26
        t.transform.rotation.z = math.sin(self.view_yaw / 2.0)
        t.transform.rotation.w = math.cos(self.view_yaw / 2.0)
        self.broadcaster.sendTransform(t)

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_future(self, future, timeout):
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None

    def send(self, client, joints, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions]
        point.velocities = [0.0] * len(joints)
        point.time_from_start = Duration(sec=int(seconds), nanosec=int(round((seconds % 1.0) * 1e9)))
        goal.trajectory.points = [point]
        handle = self.wait_future(client.send_goal_async(goal), 15.0)
        if handle is None or not handle.accepted:
            log("goal rejected or no answer")
            return None
        result = self.wait_future(handle.get_result_async(), seconds + 25.0)
        return None if result is None else result.result.error_code

    def move_arm(self, name, seconds=3.0):
        code = self.send(self.arm, ARM, POSES[name], seconds)
        self.spin_for(0.8)
        measured = [round(self.joints.get(j, float("nan")), 4) for j in ARM]
        self.records.append({"move": "arm", "target": name, "command": POSES[name], "measured": measured, "error_code": code})
        log("arm ->", name, "code", code, "measured", measured)

    def move_gripper(self, opening, seconds=2.0):
        code = self.send(self.grip, GRIP, [opening, opening], seconds)
        self.spin_for(0.8)
        measured = [round(self.joints.get(j, float("nan")), 4) for j in GRIP]
        self.records.append({"move": "gripper", "command_per_finger_m": opening, "measured_m": measured, "error_code": code})
        log("gripper ->", opening, "code", code, "measured", measured)

    def tool_position(self):
        try:
            tf = self.buffer.lookup_transform("world", "tool0", rclpy.time.Time())
            p = tf.transform.translation
            return (p.x, p.y, p.z)
        except Exception as exc:
            log("tool lookup failed", exc)
            return None


def gz_camera(position, target):
    dx, dy, dz = (target[i] - position[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    cp, sp, cy, sy = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    q = (-sp * sy, sp * cy, cp * sy, cp * cy)
    req = ("pose: {position: {x: %.4f, y: %.4f, z: %.4f}, orientation: {x: %.6f, y: %.6f, z: %.6f, w: %.6f}}"
           % (position[0], position[1], position[2], q[0], q[1], q[2], q[3]))
    proc = subprocess.run(["gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
                           "--reptype", "gz.msgs.Boolean", "--timeout", "4000", "--req", req],
                          capture_output=True, text=True, timeout=20)
    return "true" in proc.stdout


def orbit(az_deg, el_deg, dist, target=TARGET):
    az, el = math.radians(az_deg), math.radians(el_deg)
    return (target[0] + dist * math.cos(el) * math.cos(az),
            target[1] + dist * math.cos(el) * math.sin(az),
            target[2] + dist * math.sin(el))


def grab(display, path):
    env = dict(os.environ, DISPLAY=display)
    proc = subprocess.run(["python3", XTOOL, "grab", path], env=env, capture_output=True, text=True, timeout=40)
    ok = proc.returncode == 0 and os.path.exists(path)
    if not ok:
        log("grab failed", display, path, proc.stdout[-200:], proc.stderr[-300:])
    return ok


def main():
    gz_dir = os.path.join(OUT, "gazebo")
    rviz_dir = os.path.join(OUT, "rviz2")
    for folder in (gz_dir, rviz_dir):
        os.makedirs(folder, exist_ok=True)
    rclpy.init()
    node = Driver()
    for client, name in ((node.arm, "arm_controller"), (node.grip, "gripper_controller")):
        if not client.wait_for_server(timeout_sec=180.0):
            log(name, "not available")
            return 1
    log("controllers ready")
    node.move_gripper(CLOSED, 1.5)
    shots = {"gazebo": 0, "rviz2": 0}
    for pose_index, pose in enumerate(GALLERY_POSES, start=1):
        node.move_arm(pose, 3.5)
        for cam_index, (az, el, dist) in enumerate(GZ_CAMERAS, start=1):
            moved = gz_camera(orbit(az, el, dist), TARGET)
            node.spin_for(2.4)
            name = "CS113_Gazebo_%02d_%s_view%02d.png" % (pose_index, pose, cam_index)
            if grab(":99", os.path.join(gz_dir, name)):
                shots["gazebo"] += 1
            if not moved:
                log("camera move not confirmed", pose, cam_index)
        for yaw_index, yaw in enumerate(RVIZ_YAWS, start=1):
            node.view_yaw = yaw
            node.spin_for(1.0)
            name = "CS113_RViz2_%02d_%s_view%02d.png" % (pose_index, pose, yaw_index)
            if grab(":98", os.path.join(rviz_dir, name)):
                shots["rviz2"] += 1
        log("pose", pose, "done", shots)
    # gripper open/close test with close-up cameras
    node.move_arm("ready", 3.0)
    node.view_yaw = 0.0
    for step, opening in enumerate([OPEN, CLOSED, OPEN, CLOSED], start=1):
        node.move_gripper(opening, 2.0)
        tool = node.tool_position() or (0.25, 0.0, 0.30)
        label = "open" if opening > 0 else "closed"
        for cam_index, (az, el, dist) in enumerate([(30, 25, 0.38), (120, 30, 0.38)], start=1):
            gz_camera(orbit(az, el, dist, tool), tool)
            node.spin_for(2.4)
            grab(":99", os.path.join(gz_dir, "CS113_Gazebo_GripperTest_%02d_%s_cam%d.png" % (step, label, cam_index)))
        grab(":98", os.path.join(rviz_dir, "CS113_RViz2_GripperTest_%02d_%s.png" % (step, label)))
    # pick-and-place sequence, one frame per step from a fixed camera
    gz_camera(orbit(40, 26, 1.15), TARGET)
    node.view_yaw = math.radians(20)
    node.spin_for(2.0)
    for step, (kind, target, seconds) in enumerate(SEQUENCE, start=1):
        if kind == "arm":
            node.move_arm(target, seconds)
            label = target
        else:
            node.move_gripper(target, seconds)
            label = "gripper_open" if target > 0 else "gripper_close"
        node.spin_for(1.2)
        grab(":99", os.path.join(gz_dir, "CS113_Gazebo_Sequence_%02d_%s.png" % (step, label)))
        grab(":98", os.path.join(rviz_dir, "CS113_RViz2_Sequence_%02d_%s.png" % (step, label)))
    with open(os.path.join(OUT, "joint_log.json"), "w") as handle:
        json.dump(node.records, handle, indent=1)
    log("finished", shots)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
