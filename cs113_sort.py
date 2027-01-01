#!/usr/bin/env python3
"""CS-113 conveyor colour sorting. Start the scene first (terminal 1): cs113 gz_belt

  cs113 sort                 make boxes and sort them until Ctrl+C
  cs113 sort 20              stop after 20 sorted boxes
  cs113 sort --speed 0.06    belt speed in m/s (default 0.08)
  cs113 sort --gap 0.30      distance between boxes in metres (default 0.24)
  cs113 sort --mix 0.5       share of blue/red/black boxes (default 0.6, the rest are random colours)
  cs113 sort --full 8        a bin is full at 8 boxes, two layers (default 4, one layer)

Boxes appear at the start of the feed belt in random colours. The camera above the belt reads the colour
of each box. Blue, red and black boxes are stopped at the arm and put into the bin of the same colour.
Every other colour is ignored: it rides past the arm, falls off the end and disappears 2 s later.
Each bin stands on its own belt (blue left, red back, black right). A full bin is driven to the end of
that belt, falls off, disappears 2 s later, and the belt brings a new empty bin to the arm.
"""
import argparse
from collections import deque
import colorsys
import math
import multiprocessing
import random
import signal
import subprocess
import sys
import threading
import time

import numpy as np

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from gz.msgs10.double_pb2 import Double
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.gui_camera_pb2 import GUICamera
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

# --- scene (cs113_belt.sdf), metres; the robot base centre is 0 0, x forward, y left
WORLD = "/world/cs113_world"
BELT_X, BELT_TOP = 0.28, 0.06
START_Y, CAMERA_Y, ARM_Y = 0.60, 0.20, 0.0       # boxes travel towards -y
BOX = 0.04
BINS = {"blue": 90.0, "red": 180.0, "black": -90.0}    # direction of each bin belt, seen from the arm (deg)
BIN_R, BIN_NEW_R = 0.275, 0.62                   # bin centre at the arm / where a new bin is put on its belt
BIN_SPEED = 0.20                                 # m/s of the bin belts
FALL_DELAY = 2.0                                 # s (simulation time) before something that fell disappears
SORTED_RGB = {"blue": (0.05, 0.20, 0.90), "red": (0.85, 0.08, 0.08), "black": (0.04, 0.04, 0.04)}
OTHER_RGB = {"green": (0.15, 0.70, 0.20), "yellow": (0.95, 0.80, 0.05), "orange": (0.95, 0.45, 0.05),
             "purple": (0.55, 0.15, 0.80), "white": (0.92, 0.92, 0.92), "cyan": (0.10, 0.75, 0.80),
             "pink": (0.95, 0.45, 0.70)}

# --- arm (same kinematics as cs113_custom.py); tool heights with the gripper pointing down
L1, L2, TOOL, SHOULDER_Z = 0.1907, 0.1404, 0.100, 0.24
LIMITS = ((-30, 110), (-10, 90), (-90, 90))      # shoulder, elbow, wrist pitch (deg)
HOVER_Z, CARRY_Z, DROP_Z, GRASP_ABOVE = 0.140, 0.190, 0.142, 0.012
READY = [0.35, 1.05, 1.40]
OPEN, SQUEEZE = 0.024, 0.017                     # m per finger
SPOTS = ((-0.03, -0.03), (-0.03, 0.03), (0.03, -0.03), (0.03, 0.03))   # 4 places per layer in a bin

ARM_JOINTS = ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint"]
FINGERS = ["left_finger_joint", "right_finger_joint"]


def read_colour(rgb):
    """Name the colour of a box from its pixels (RGB 0-255), the way the camera sees it."""
    hue, sat, val = colorsys.rgb_to_hsv(*(float(v) / 255 for v in rgb))
    hue *= 360
    if val < 0.35:
        return "black"
    if sat < 0.15:
        return "white"
    for name, low, high in (("red", 345, 375), ("orange", 15, 46), ("yellow", 46, 75), ("green", 75, 155),
                            ("cyan", 155, 202), ("blue", 202, 250), ("purple", 250, 305), ("pink", 305, 345)):
        if low <= hue < high or low <= hue + 360 < high:
            return name
    return "unknown"


def box_sdf(name, rgb):
    colour = " ".join(f"{v:.3f}" for v in rgb) + " 1"
    size = f"<geometry><box><size>{BOX} {BOX} {BOX}</size></box></geometry>"
    return f"""<sdf version="1.8"><model name="{name}"><link name="link">
<inertial><mass>0.05</mass><inertia><ixx>1.333e-05</ixx><iyy>1.333e-05</iyy><izz>1.333e-05</izz></inertia></inertial>
<collision name="collision">{size}<surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction>
<contact><ode><kp>1000000</kp><kd>100</kd><min_depth>0.001</min_depth></ode></contact></surface></collision>
<visual name="visual">{size}<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse>
<specular>0.1 0.1 0.1 1</specular></material></visual></link></model></sdf>"""


def gazebo_requests(inbox, other_end):
    """Helper process: sends the create, remove and view requests to Gazebo one after the other.

    request() of gz.transport stops every thread of its own process until Gazebo has answered, so it
    must not run in the process that has to stop the belt in time.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    other_end.close()
    node = GzNode()
    while True:
        try:
            service, kind, data = inbox.recv()
        except EOFError:                         # the sorter has finished
            return
        node.request_raw(service, data, kind, "gz.msgs.Boolean", 2000)


class Box:
    def __init__(self, name, true_colour, made_at):
        self.name, self.true_colour, self.made_at = name, true_colour, made_at
        self.number = int(name.rsplit("_", 1)[1])
        self.track = deque(maxlen=90)            # (sim time, x, y, z, yaw)
        self.votes = []
        self.colour = None                       # what the camera decided
        self.state = "belt"                      # belt -> gripper -> bin, or belt -> passed -> fallen
        self.fell_at = None
        self.lost = False                        # found outside its bin

    def where(self, t=None):
        """Latest (t, x, y, z, yaw), or y interpolated at simulation time t."""
        if t is None:
            return self.track[-1]
        before = None
        for sample in self.track:
            if sample[0] >= t:
                if before is None or sample[0] == before[0]:
                    return sample
                k = (t - before[0]) / (sample[0] - before[0])
                return tuple(a + k * (b - a) for a, b in zip(before, sample))
            before = sample
        return before


class Bin:
    """A coloured bin on its own belt: coming -> ready -> leaving -> fallen -> coming -> ..."""

    def __init__(self, colour, node):
        self.colour, self.name = colour, f"bin_{colour}"
        self.angle = math.radians(BINS[colour])
        self.belt = node.advertise(f"/model/conveyor_{colour}/link/belt/track_cmd_vel", Double)
        self.sent, self.sent_at = None, 0.0      # last speed command
        self.track = deque(maxlen=8)             # (sim time, x, y, z, yaw, upright: 1 = level)
        self.boxes = []                          # boxes in the bin
        self.state, self.since = "unknown", 0.0
        self.changed = 0                         # full bins sent away

    def enter(self, state, t):
        self.state, self.since = state, t

    def radius(self):
        """Distance from the robot base along the bin belt."""
        _, x, y = self.track[-1][:3]
        return x * math.cos(self.angle) + y * math.sin(self.angle)

    def still(self):
        xs, ys = [s[1] for s in self.track], [s[2] for s in self.track]
        return len(self.track) == self.track.maxlen and max(xs) - min(xs) < 0.0005 and max(ys) - min(ys) < 0.0005

    def at_arm(self):
        return abs(self.radius() - BIN_R) < 0.008 and self.track[-1][5] > 0.99 and self.still()

    def tipped(self):
        """Over the end of its belt."""
        return self.track[-1][3] < BELT_TOP - 0.012 or self.track[-1][5] < 0.94

    def drive(self, speed):
        """Speed of the bin belt (+ = away from the arm), repeated once a second."""
        if speed != self.sent or time.monotonic() - self.sent_at > 1.0:
            message = Double()
            message.data = speed
            self.belt.publish(message)
            self.sent, self.sent_at = speed, time.monotonic()

    def place(self, height, count):
        """Arm pose above place number `count`, where the bin stands now, box parallel to the bin walls."""
        if self.state == "ready":
            _, x, y, _, yaw, _ = self.track[-1]
        else:                                    # not there yet: where it is going to stand
            x, y, yaw = BIN_R * math.cos(self.angle), BIN_R * math.sin(self.angle), self.angle
        along, across = SPOTS[count % len(SPOTS)]
        x, y = (x + along * math.cos(yaw) - across * math.sin(yaw),
                y + along * math.sin(yaw) + across * math.cos(yaw))
        return pose(x, y, height, square(math.atan2(y, x) - yaw))

    def holds(self, box):
        """True when the whole box is between the walls of the bin (inner width 13 cm)."""
        _, x, y, z, yaw, _ = self.track[-1]
        dx, dy = box.where()[1] - x, box.where()[2] - y
        along, across = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
        return abs(along) < 0.047 and abs(across) < 0.047 and 0 < box.where()[3] - z < 0.12


class Line(threading.Thread):
    """Belts, camera and box supply. Runs beside the arm so boxes keep coming while it works."""

    def __init__(self, options, outbox):
        super().__init__(daemon=True)
        self.options, self.outbox = options, outbox
        self.node, self.lock = GzNode(), threading.RLock()
        self.boxes, self.time = {}, 0.0
        self.waiting = None                      # box stopped at the arm
        self.hold = False                        # arm is working at the belt: keep it stopped
        self.running = True
        self.counts = {"made": 0, "ignored": 0, "misread": 0, "missed": 0, "outside": 0}
        self.prefix = f"box_{random.randint(100, 999)}_"
        self.belt = self.node.advertise("/model/conveyor/link/belt/track_cmd_vel", Double)
        self.images = 0
        self.strays, self.removed = set(), {}    # boxes to clear away / when a box was removed
        self.bins = {colour: Bin(colour, self.node) for colour in BINS}
        self.bin_names = {item.name: item for item in self.bins.values()}
        self.node.subscribe(Pose_V, WORLD + "/dynamic_pose/info", self.on_poses)
        self.node.subscribe(Image, "/belt_camera", self.on_image)

    # --- Gazebo callbacks
    def on_poses(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            self.time = t
            for p in msg.pose:
                box, q = self.boxes.get(p.name), p.orientation
                if box is not None or p.name in self.bin_names:
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    spot = (t, p.position.x, p.position.y, p.position.z, yaw)
                    if box is not None:
                        box.track.append(spot)
                    else:
                        self.bin_names[p.name].track.append(spot + (1 - 2 * (q.x * q.x + q.y * q.y),))
                elif p.name.startswith("box_") and time.monotonic() - self.removed.get(p.name, -9.0) > 3.0:
                    self.strays.add(p.name)      # left over from an earlier run

    def on_image(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        row, col = msg.height // 2, msg.width // 2
        rgb = np.median(frame[row - 7:row + 7, col - 7:col + 7].reshape(-1, 3), axis=0)
        with self.lock:
            self.images += 1
            for box in self.boxes.values():
                if box.state == "belt" and box.colour is None and box.track:
                    spot = box.where(t)
                    if spot and abs(spot[2] - CAMERA_Y) < 0.011 and spot[3] > BELT_TOP:
                        box.votes.append(read_colour(rgb))

    # --- Gazebo requests
    def ask(self, service, message):
        with self.lock:
            self.outbox.send((service, message.DESCRIPTOR.full_name, message.SerializeToString()))

    def run_belt(self, speed):
        message = Double()
        message.data = speed
        self.belt.publish(message)

    def make_box(self):
        self.counts["made"] += 1
        if random.random() < self.options.mix:
            colour = random.choice(list(SORTED_RGB))
            rgb = SORTED_RGB[colour]
        else:
            colour = random.choice(list(OTHER_RGB))
            rgb = OTHER_RGB[colour]
        name = f"{self.prefix}{self.counts['made']:04d}"
        request = EntityFactory()
        request.sdf, request.name, request.allow_renaming = box_sdf(name, rgb), name, False
        request.pose.position.x, request.pose.position.y = BELT_X, START_Y
        request.pose.position.z = BELT_TOP + BOX / 2 + 0.001
        request.pose.orientation.w = 1.0
        with self.lock:
            self.boxes[name] = Box(name, colour, self.time)
            self.ask(WORLD + "/create", request)

    def remove(self, name):
        request = Entity()
        request.name, request.type = name, Entity.MODEL
        with self.lock:
            self.boxes.pop(name, None)
            self.removed[name] = time.monotonic()
            self.ask(WORLD + "/remove", request)

    # --- main loop
    def decide_colours(self):
        for box in self.boxes.values():
            if box.state == "belt" and box.colour is None and box.track and box.where()[2] < CAMERA_Y - 0.03:
                box.colour = max(set(box.votes), key=box.votes.count) if box.votes else "unknown"
                if box.colour != box.true_colour:
                    self.counts["misread"] += 1
                fate = f"-> {box.colour} bin" if box.colour in BINS else "-> ignored"
                say(self.time, f"camera: box {box.number:<3d} is {box.colour:<7s} {fate}")

    def find_waiting(self):
        """The first sortable box that has reached the arm, if any."""
        for box in self.boxes.values():
            if box.state == "belt" and box.colour in BINS and box.track:
                y = box.where()[2]
                if y < ARM_Y - 0.08:             # out of reach (the computer was very busy): let it go
                    box.state = "passed"
                    self.counts["missed"] += 1
                    say(self.time, f"arm: box {box.number} went past")
                elif y <= ARM_Y + 0.003:
                    return box
        return None

    def drop_fallen(self):
        for box in list(self.boxes.values()):
            if box.state in ("belt", "passed") and box.track and box.where()[3] < BELT_TOP + BOX / 2 - 0.012:
                box.state, box.fell_at = "fallen", self.time
            elif box.state == "fallen" and self.time - box.fell_at >= FALL_DELAY:
                if box.colour not in BINS:
                    self.counts["ignored"] += 1
                say(self.time, f"belt end: box {box.number:<3d} ({box.colour or box.true_colour}) removed "
                               f"{self.time - box.fell_at:.1f} s after it fell")
                self.remove(box.name)

    def move_bins(self):
        """Full bins out, new bins in."""
        for item in self.bins.values():
            if not item.track:
                continue
            speed, waited = 0.0, self.time - item.since
            if item.state == "unknown" and item.still():     # the start: use the bin that is there
                item.enter("ready" if item.at_arm() else "fallen", self.time - FALL_DELAY)
            elif item.state == "leaving":
                speed = BIN_SPEED
                if item.tipped() or waited > 12.0:
                    item.enter("fallen", self.time)
            elif item.state == "fallen":
                speed = BIN_SPEED                            # push it clear of the belt
                if waited >= FALL_DELAY:
                    if item.boxes:
                        say(self.time, f"{item.colour} bin with {len(item.boxes)} boxes removed {waited:.1f} s "
                                       f"after it fell; a new one is coming")
                    for box in item.boxes:
                        self.remove(box.name)
                    item.boxes.clear()
                    self.put_bin(item, BIN_NEW_R)
                    item.enter("coming", self.time)
            elif item.state == "coming":
                speed = -BIN_SPEED                           # it runs against the stop in front of the arm
                if waited > 0.5 and item.at_arm():
                    item.enter("ready", self.time)
                    speed = 0.0
                elif waited > 10.0:                          # stuck on the way: put it there
                    self.put_bin(item, BIN_R)
                    item.enter("coming", self.time)
            item.drive(speed)

    def put_bin(self, item, radius):
        """Put the (emptied) bin on its belt at this distance from the arm."""
        request = Pose()
        request.name = item.name
        request.position.x, request.position.y = radius * math.cos(item.angle), radius * math.sin(item.angle)
        request.position.z = BELT_TOP + 0.001
        request.orientation.w, request.orientation.z = math.cos(item.angle / 2), math.sin(item.angle / 2)
        item.track.clear()
        self.ask(WORLD + "/set_pose", request)

    def send_away(self, item):
        with self.lock:
            item.changed += 1
            item.enter("leaving", self.time)

    def run(self):
        last_command, last_sent = None, 0.0
        newest = None
        while self.running:
            with self.lock:
                for name in list(self.strays):
                    self.strays.discard(name)
                    self.remove(name)
                self.decide_colours()
                self.drop_fallen()
                self.move_bins()
                if self.waiting is None and not self.hold:
                    self.waiting = self.find_waiting()
                speed = 0.0 if self.hold or self.waiting else self.options.speed
                on_belt = [b for b in self.boxes.values() if b.state == "belt"]
                newest = max(on_belt, key=lambda b: b.name, default=None)
                if newest and not newest.track and self.time - newest.made_at > 3.0:
                    self.boxes.pop(newest.name)  # Gazebo did not make it: try again
                    newest = None
                room = newest is None or (newest.track and newest.where()[2] < START_Y - self.options.gap)
            if speed != last_command or time.monotonic() - last_sent > 1.0:
                self.run_belt(speed)
                last_command, last_sent = speed, time.monotonic()
            if room and speed > 0:
                self.make_box()
            time.sleep(0.01)
        self.run_belt(0.0)
        for item in self.bins.values():
            item.drive(0.0)

    # --- used by the arm
    def wait_for_time(self):
        deadline = time.monotonic() + 15.0
        while self.time == 0.0:
            if time.monotonic() > deadline:
                raise RuntimeError("Gazebo is paused. Press play and try again")
            time.sleep(0.05)

    def next_box(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                box = self.waiting
                if box is not None and len(box.track) >= 8:
                    recent = list(box.track)[-8:]
                    if max(s[2] for s in recent) - min(s[2] for s in recent) < 0.0004:
                        return box
            time.sleep(0.01)
        return None

    def set_state(self, box, state):
        with self.lock:
            box.state = state

    def release(self):
        """The arm has lifted the box (or given up): let the belt run again."""
        with self.lock:
            self.hold, self.waiting = False, None


class Arm(Node):
    def __init__(self, clock):
        super().__init__("cs113_sorter")
        self.clock = clock                       # simulation time: a slow or paused Gazebo is no error
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.joints, self.samples = {}, 0
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))
        self.samples += 1

    def ready(self):
        for client in (self.arm, self.grip):
            if not client.wait_for_server(timeout_sec=40.0):
                raise RuntimeError("the arm controllers are not running. Start the scene first: cs113 gz_belt")
        self.fresh()

    def fresh(self):
        target, deadline = self.samples + 2, time.monotonic() + 5.0
        while self.samples < target and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not all(j in self.joints for j in ARM_JOINTS + FINGERS):
            raise RuntimeError("no /joint_states from the arm. Is Gazebo paused?")

    def connected(self):
        return self.arm.server_is_ready() and self.grip.server_is_ready()

    def wait(self, future, seconds):
        """Spin until the future is done, for at most this much simulation time."""
        limit = self.clock() + seconds
        while not future.done():
            rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
            if not future.done() and not self.connected():
                raise RuntimeError("Gazebo was closed")
            if not future.done() and self.clock() > limit:
                raise RuntimeError("a motion of the arm did not finish")
        return future.result()

    def wait_until(self, condition, seconds):
        """Wait until the condition is true, for at most this much simulation time."""
        limit = self.clock() + seconds
        while not condition() and self.clock() < limit:
            rclpy.spin_once(self, timeout_sec=0.05)
            if not self.connected():
                raise RuntimeError("Gazebo was closed")
        return condition()

    def send(self, client, joints, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        point.velocities = [0.0] * len(joints)
        point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        goal.trajectory.points = [point]
        handle = self.wait(client.send_goal_async(goal), 10.0)
        if not handle.accepted:
            raise RuntimeError("the arm controller rejected a motion")
        result = self.wait(handle.get_result_async(), seconds + 15.0).result
        if result.error_code != 0:
            raise RuntimeError(f"motion error {result.error_code}: {result.error_string}")

    def move(self, target, slowest=0.35):
        """Joint move timed from the real actuator speeds (waist 6, shoulder/elbow 1.6 rad/s)."""
        now = [self.joints[j] for j in ARM_JOINTS]
        seconds = max([slowest, abs(target[0] - now[0]) / 2.6]
                      + [abs(a - b) / 1.0 for a, b in zip(target[1:4], now[1:4])]
                      + [abs(target[4] - now[4]) / 6.0])
        self.send(self.arm, ARM_JOINTS, target, seconds)

    def open(self):
        self.send(self.grip, FINGERS, [OPEN, OPEN], 0.35)

    def close(self):
        """Close on a box and return the measured opening in mm."""
        self.send(self.grip, FINGERS, [SQUEEZE, SQUEEZE], 0.4)
        self.fresh()
        return 1000 * sum(self.joints[j] for j in FINGERS)


def pose(x, y, height, roll=0.0):
    """Joint angles with the gripper pointing straight down at x y and the tool point at this height."""
    r, dz = math.hypot(x, y), height + TOOL - SHOULDER_Z
    c = (r * r + dz * dz - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1 <= c <= 1:
        raise ValueError(f"x={x:.3f} y={y:.3f} is out of reach")
    elbow = math.acos(c)
    shoulder = math.atan2(r, dz) - math.atan2(L2 * math.sin(elbow), L1 + L2 * c)
    angles = [shoulder, elbow, math.pi - shoulder - elbow]
    if any(not low <= math.degrees(a) <= high for a, (low, high) in zip(angles, LIMITS)):
        raise ValueError(f"x={x:.3f} y={y:.3f} needs a joint angle outside its limits")
    return [math.atan2(y, x)] + angles + [roll]


def square(angle):
    """Same angle within +-45 deg: a cube looks the same every 90 deg."""
    return (angle + math.pi / 4) % (math.pi / 2) - math.pi / 4


def say(sim_time, text):
    print(f"[{sim_time:7.1f} s] {text}", flush=True)


def scene_view():
    """Camera pose for the Gazebo window that shows the belt, the arm and the bins."""
    eye, target = (0.6, -0.45, 0.94), (0.12, -0.11, 0.06)
    d = [t - e for t, e in zip(target, eye)]
    yaw, pitch = math.atan2(d[1], d[0]), math.atan2(-d[2], math.hypot(d[0], d[1]))
    view = GUICamera()
    view.pose.position.x, view.pose.position.y, view.pose.position.z = eye
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    o = view.pose.orientation
    o.w, o.x, o.y, o.z = cy * cp, -sy * sp, cy * sp, sy * cp
    return view


def sort(options):
    models = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=30).stdout
    if "conveyor" not in models or "bin_blue" not in models:
        raise RuntimeError("no conveyor in Gazebo. Start the scene first in terminal 1: cs113 gz_belt")
    random.seed(options.seed)
    fork = multiprocessing.get_context("fork")
    inbox, outbox = fork.Pipe(duplex=False)
    helper = fork.Process(target=gazebo_requests, args=(inbox, outbox), daemon=True)
    helper.start()                               # before ROS and Gazebo threads exist in this process
    inbox.close()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    line = Line(options, outbox)
    arm = Arm(lambda: line.time)
    sorted_boxes = {colour: 0 for colour in BINS}
    hover = pose(BELT_X, ARM_Y, HOVER_Z)
    try:
        arm.ready()
        line.wait_for_time()
        line.ask("/gui/move_to/pose", scene_view())        # no effect without a Gazebo window
        print("Arm to the belt ...", flush=True)
        arm.open()
        arm.move([arm.joints["waist_joint"]] + READY + [0.0], 1.5)
        arm.move([0.0] + READY + [0.0], 1.0)
        arm.move(hover, 1.2)
        line.start()
        say(line.time, "boxes are coming; blue, red and black go to their bins, other colours fall off the end")
        camera_check = line.time + 10.0
        while options.count is None or sum(sorted_boxes.values()) < options.count:
            box = line.next_box(3.0)
            if box is None:
                if not arm.connected():
                    raise RuntimeError("Gazebo was closed")
                if not line.is_alive():
                    raise RuntimeError("the belt control stopped")
                if line.images == 0 and line.time > camera_check:
                    raise RuntimeError("the belt camera sends no pictures, so no colour can be read")
                continue
            line.hold = True
            _, x, y, z, yaw = box.where()
            roll = square(math.atan2(y, x) - yaw)
            arm.move(pose(x, y, z + GRASP_ABOVE, roll))
            opening = arm.close()
            if not 36 <= opening <= 44:
                line.counts["missed"] += 1
                say(line.time, f"arm: missed box {box.number} (fingers {opening:.0f} mm) - it goes on")
                arm.open()
                arm.move(hover)
                line.set_state(box, "passed")
                line.release()
                continue
            arm.move(pose(x, y, CARRY_Z, roll))
            line.set_state(box, "gripper")
            line.release()
            colour, target = box.colour, line.bins[box.colour]
            if target.state != "ready":          # its bin is being changed: wait above the empty place
                arm.move(target.place(CARRY_Z, 0))
                if not arm.wait_until(lambda: target.state == "ready", 40.0):
                    raise RuntimeError(f"no new {colour} bin came")
            place = len(target.boxes)
            arm.move(target.place(CARRY_Z, place))
            arm.move(target.place(DROP_Z, place))
            arm.open()
            target.boxes.append(box)
            line.set_state(box, "bin")
            arm.move(target.place(CARRY_Z, place))
            sorted_boxes[colour] += 1
            total = sum(sorted_boxes.values())
            say(line.time, f"arm: box {box.number:<3d} -> {colour} bin   (blue {sorted_boxes['blue']}, "
                           f"red {sorted_boxes['red']}, black {sorted_boxes['black']})")
            for other in target.boxes:
                if not other.lost and not target.holds(other):
                    other.lost = True
                    line.counts["outside"] += 1
                    say(line.time, f"warning: box {other.number} is not in the {colour} bin")
            if len(target.boxes) >= options.full:
                say(line.time, f"{colour} bin is full ({options.full}): its belt takes it away")
                line.send_away(target)
            arm.move(hover)
        if not arm.wait_until(lambda: all(b.state == "ready" for b in line.bins.values()), 40.0):
            say(line.time, "a bin is still on its way")
        print(f"Done: {total} boxes sorted.", flush=True)
    except KeyboardInterrupt:
        print("\nStopping ...", flush=True)
    finally:
        line.running = False
        if line.is_alive():
            line.join(3.0)
        counts = line.counts
        if counts["made"]:
            print(f"Sorted {sum(sorted_boxes.values())} (blue {sorted_boxes['blue']}, red {sorted_boxes['red']}, "
                  f"black {sorted_boxes['black']}), ignored {counts['ignored']}, made {counts['made']}, "
                  f"camera misreads {counts['misread']}, missed {counts['missed']}, "
                  f"outside a bin {counts['outside']}, bins changed {sum(b.changed for b in line.bins.values())}",
                  flush=True)
        if arm.connected():
            for name in list(line.boxes):
                line.remove(name)
            try:
                arm.open()
                arm.move([arm.joints["waist_joint"]] + READY + [0.0], 1.0)
                arm.move([0.0, 0.0, 0.0, 0.0, 0.0], 2.0)
                arm.send(arm.grip, FINGERS, [0.0, 0.0], 0.8)
            except (Exception, KeyboardInterrupt):
                pass
        outbox.close()
        helper.join(10.0)
        arm.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(prog="cs113 sort", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("count", nargs="?", type=int, default=None, help="stop after this many sorted boxes")
    parser.add_argument("--speed", type=float, default=0.08, help="belt speed, m/s (0.02-0.15)")
    parser.add_argument("--gap", type=float, default=0.24, help="distance between boxes, m (0.12-0.60)")
    parser.add_argument("--mix", type=float, default=0.6, help="share of blue/red/black boxes (0-1)")
    parser.add_argument("--full", type=int, default=4, help="boxes in a full bin (1-8)")
    parser.add_argument("--seed", type=int, default=None, help="same colour order every time")
    options = parser.parse_args()
    for name, low, high in (("speed", 0.02, 0.15), ("gap", 0.12, 0.60), ("mix", 0.0, 1.0), ("full", 1, 8)):
        if not low <= getattr(options, name) <= high:
            parser.error(f"--{name} must be between {low} and {high}")
    if options.count is not None and options.count < 1:
        parser.error("the number of boxes must be 1 or more")
    try:
        sort(options)
    except (RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
        print(f"CS-113: {error}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
