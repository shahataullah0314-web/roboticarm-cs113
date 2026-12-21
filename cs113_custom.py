#!/usr/bin/env python3
"""CS-113 saved pick and drop points for the Gazebo 40 mm cube.

Input is a floor point in metres: X forward, Y left, Z zero. The saved point
is not the cube centre. Run via cs113.sh; see README.md for the short commands.
A tray added with cs113 ad_bx on the drop point is used automatically.
"""

import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time

POINTS = Path.home() / '.cs113_points.json'
DEFAULT = {'p': [0.26, 0.0, 0.0], 'd': [0.0, 0.26, 0.0]}
INPUT_MIN, INPUT_MAX = 0.22, 0.32
L1, L2, TOOL, SHOULDER_Z = 0.1907, 0.1404, 0.100, 0.24
LIMITS_DEG = ((-30, 110), (-10, 90), (-90, 90))
LIFT, APPROACH = 0.120, 0.110
GRASP, PLACE = 0.032, 0.034
CUBE_HALF = 0.020
OBJECTS = Path.home() / '.cs113_objects.json'   # trays and objects added by cs113 ad_bx / ad_obj
TRAY_FLOOR = 0.005                              # tray floor thickness (m)


def check(name, point):
    if not isinstance(point, (list, tuple)) or len(point) != 3:
        raise ValueError(f'{name}: enter three values: X Y 0')
    if not all(isinstance(v, (float, int)) and math.isfinite(v) for v in point):
        raise ValueError(f'{name}: use finite numbers in metres.')
    x, y, z = point
    if z != 0:
        raise ValueError(f'{name}: z must be 0 (floor).')
    r = math.hypot(x, y)
    if not INPUT_MIN <= r <= INPUT_MAX:
        raise ValueError(f'{name}: radius {r:.4f} m is outside the 0.22 to 0.32 m input range.')
    return r


def load():
    if not POINTS.exists():
        return DEFAULT.copy()
    try:
        points = json.loads(POINTS.read_text(encoding='utf-8'))
        for key in ('p', 'd'):
            check(key.upper(), points[key])
        return points
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f'Check {POINTS}: {error}') from error


def show(points):
    print(f"pick={points['p']}  drop={points['d']}")


def set_point(key, values):
    try:
        point = [float(value) for value in values]
    except ValueError as error:
        raise ValueError(f'Use: cs113 setup_point_loc_{key} X Y 0') from error
    label = 'Pick' if key == 'p' else 'Drop'
    radius = check(label, point)
    points = load()
    points[key] = point
    POINTS.write_text(json.dumps(points) + '\n', encoding='utf-8')
    print(f'{label} point saved ({radius:.4f} m from base).')
    show(points)
    # Preserve the original point-entry range. A stored point is not a motion guarantee.
    if not 0.24 <= radius <= 0.31:
        print('Near a reach limit. For the full demo, use a radius of 0.24 to 0.31 m.')


def pose(point, height, roll):
    """Planar inverse kinematics for a downward tool, with actual joint checks."""
    x, y, _ = point
    radius = math.hypot(x, y)
    dz = height + TOOL - SHOULDER_Z
    cosine = (radius**2 + dz**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if not -1 <= cosine <= 1:
        raise ValueError('The tool cannot reach this height at that radius.')
    elbow = math.acos(cosine)
    shoulder = math.atan2(radius, dz) - math.atan2(L2 * math.sin(elbow), L1 + L2 * cosine)
    pitch = math.pi - shoulder - elbow
    for angle, (low, high) in zip((shoulder, elbow, pitch), LIMITS_DEG):
        if not low <= math.degrees(angle) <= high:
            raise ValueError('A required arm angle is outside the joint limits.')
    return [math.atan2(y, x), shoulder, elbow, pitch, roll]


def plan(points, floor=0.0):
    """Validate all 13 step endpoints before moving either the cube or the arm.

    floor: height of a tray floor under the drop point (0 when dropping on the ground).
    """
    pick, drop = points['p'], points['d']
    # The cube starts aligned with the world. Close across faces, not corners.
    # The four equivalent wrist rolls are separated by 90 degrees.
    yaw = math.atan2(pick[1], pick[0])
    roll = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4

    def target(point, height):
        try:
            return pose(point, height, roll)
        except ValueError as error:
            label = 'Pick' if point is pick else 'Drop'
            raise ValueError(f'{label}: {error} Try a radius of 0.24 to 0.31 m.') from error

    home = [0.0] * 5
    opened = [0.024, 0.024]
    return [
        ('arm', home, 3.0, 'home'),
        ('arm', target(pick, LIFT), 3.0, 'above pick point'),
        ('grip', opened, 1.5, 'gripper open'),
        ('arm', target(pick, APPROACH), 2.5, 'pre-grasp'),
        ('arm', target(pick, GRASP), 2.5, 'grasp position'),
        ('grip', [0.017, 0.017], 2.0, 'close on cube'),
        ('arm', target(pick, LIFT), 2.5, 'lift'),
        ('arm', target(drop, LIFT), 3.5, 'transfer to drop point'),
        ('arm', target(drop, PLACE + floor), 2.5, 'place'),
        ('grip', opened, 1.5, 'release'),
        ('arm', target(drop, LIFT), 2.0, 'retreat'),
        ('arm', home, 3.5, 'home'),
        ('grip', [0.0, 0.0], 1.5, 'gripper close'),
    ]


def cube_pose():
    """Read the main cube's position and rotation from Gazebo Sim 8."""
    query = subprocess.run(
        ['gz', 'model', '-m', 'target_cube', '-p'],
        capture_output=True, text=True, timeout=20,
    )
    numbers = re.findall(
        r'\[\s*([-0-9.e+]+)\s+([-0-9.e+]+)\s+([-0-9.e+]+)\s*\]',
        query.stdout.split('Pose', 1)[-1],
    )
    if len(numbers) < 2:
        return None
    return tuple(float(value) for triple in numbers[:2] for value in triple)


def move_cube(x, y):
    request = (
        f'name: "target_cube", position: {{x: {x}, y: {y}, z: {CUBE_HALF}}}, '
        'orientation: {w: 1.0}'
    )
    for _ in range(2):
        response = subprocess.run(
            ['gz', 'service', '-s', '/world/cs113_world/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '8000', '--req', request],
            capture_output=True, text=True, timeout=15,
        )
        if 'true' in response.stdout:
            return
        # A service timeout can occur even when the change was applied.
        actual = cube_pose()
        if actual and math.dist(actual[:3], (x, y, CUBE_HALF)) < 0.002:
            if all(abs(a) < 0.01 for a in actual[3:]):
                return
    raise RuntimeError('Cannot reset the cube. Is cs113 gz_sim running and unpaused?')


def live_models():
    """Names of the models in the running world (empty when Gazebo is not running)."""
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=20).stdout
    return set(re.findall(r'^\s*-\s*(\S+)\s*$', out, flags=re.M))


def model_xy(name):
    query = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True, timeout=20)
    numbers = re.findall(r'\[\s*([-0-9.e+]+)\s+([-0-9.e+]+)\s+([-0-9.e+]+)\s*\]',
                         query.stdout.split('Pose', 1)[-1])
    return (float(numbers[0][0]), float(numbers[0][1])) if numbers else None


def scene(points_to_keep_free, drop=None):
    """Refuse when an added object or tray is in the way; return the tray floor height at the drop point."""
    try:
        added = json.loads(OBJECTS.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return 0.0
    live = live_models()
    floor = 0.0
    for name, xy in added.get('boxes', {}).items():
        if name not in live:
            continue
        for label, point in points_to_keep_free:
            if math.dist(xy, point[:2]) < 0.11:
                raise ValueError(f'Tray {name} is on the {label} point. Move it: cs113 ad_bx {name} X Y')
        if drop is not None:
            gap = math.dist(xy, drop[:2])
            if gap <= 0.03:
                floor = TRAY_FLOOR
            elif gap < 0.11:
                raise ValueError(f'Tray {name} is {100 * gap:.0f} cm from the drop point and its wall is in the '
                                 f'way. Centre it on the drop point: cs113 ad_bx {name}')
    for name in added.get('objects', {}):
        if name not in live:
            continue
        xy = model_xy(name)
        if xy is None:
            continue
        for label, point in points_to_keep_free + ([('drop', drop)] if drop is not None else []):
            if math.dist(xy, point[:2]) < 0.08:
                raise ValueError(f'Object {name} is on the {label} point. Move it: cs113 ad_obj {name} X Y')
    return floor


def run():
    points = load()
    pick, drop = points['p'], points['d']
    floor = scene([('pick', pick)], drop)
    steps = plan(points, floor)
    print(f'Fetching box from pick={pick}, dropping at drop={drop}', flush=True)

    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    arm_joints = ['waist_joint', 'shoulder_joint', 'elbow_joint',
                  'wrist_pitch_joint', 'wrist_roll_joint']
    fingers = ['left_finger_joint', 'right_finger_joint']

    class Demo(Node):
        def __init__(self):
            super().__init__('cs113_custom_demo')
            self.arm = ActionClient(self, FollowJointTrajectory,
                                    '/arm_controller/follow_joint_trajectory')
            self.grip = ActionClient(self, FollowJointTrajectory,
                                     '/gripper_controller/follow_joint_trajectory')
            self.joints = {}
            self.samples = 0
            self.create_subscription(JointState, '/joint_states', self.observe, 10)

        def observe(self, state):
            self.joints.update(zip(state.name, state.position))
            self.samples += 1

        def send(self, kind, positions, seconds):
            client = self.arm if kind == 'arm' else self.grip
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = arm_joints if kind == 'arm' else fingers
            point = JointTrajectoryPoint()
            point.positions = list(positions)
            point.velocities = [0.0] * len(positions)
            point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
            goal.trajectory.points = [point]
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, sent, timeout_sec=30.0)
            handle = sent.result() if sent.done() else None
            if handle is None or not handle.accepted:
                raise RuntimeError('Controller did not accept the goal. Check cs113 gz_sim.')
            done = handle.get_result_async()
            rclpy.spin_until_future_complete(self, done, timeout_sec=5 * seconds + 30)
            if not done.done():
                handle.cancel_goal_async()
                raise RuntimeError('Motion timed out. Is Gazebo paused?')
            result = done.result().result
            if result.error_code != 0:
                raise RuntimeError(f'Controller error {result.error_code}: {result.error_string}')

        def check_grasp(self):
            after = self.samples + 2
            deadline = time.monotonic() + 3.0
            while self.samples < after and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
            if self.samples < after or not all(j in self.joints for j in fingers):
                raise RuntimeError('No fresh finger positions from /joint_states.')
            gap = 1000 * sum(self.joints[j] for j in fingers)
            print(f'    pads stopped at {gap:.1f} mm', flush=True)
            if not 36 <= gap <= 44:
                raise RuntimeError('Grasp failed. The pads did not stop on the 40 mm cube.')

    rclpy.init()
    node = Demo()
    try:
        print('Waiting for controllers...', flush=True)
        for controller in (node.arm, node.grip):
            if not controller.wait_for_server(timeout_sec=35.0):
                raise RuntimeError('Start cs113 gz_sim and wait for both motion controllers.')
        move_cube(pick[0], pick[1])
        for step, (kind, positions, seconds, label) in enumerate(steps, 1):
            print(f'[{step}] {label}', flush=True)
            node.send(kind, positions, seconds)
            if step == 6:
                node.check_grasp()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    actual = cube_pose()
    if actual is None:
        raise RuntimeError('Motion ended, but the cube pose could not be read.')
    x, y, z = actual[:3]
    print(f'Cube centre: x={x:.4f} y={y:.4f} z={z:.4f} m')
    if math.hypot(x - drop[0], y - drop[1]) > 0.01 or abs(z - CUBE_HALF - floor) > 0.005:
        raise RuntimeError('Cube not at the requested floor point. Check cs113 cube_loc.')
    print('Done: box fetched and dropped' + (' into the tray.' if floor else '.'))


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'show'
    if mode in ('p', 'd'):
        set_point(mode, sys.argv[2:])
    elif mode == 'show':
        show(load())
    elif mode == 'rst':
        scene([('start', [0.26, 0.0, 0.0])])
        move_cube(0.26, 0.0)
        print('Cube reset to x=0.26, y=0. Saved points unchanged.')
    elif mode == 'run':
        run()
    else:
        raise ValueError('Run cs113 help for the list of commands.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
        print(f'CS-113: {error}', file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(130)
