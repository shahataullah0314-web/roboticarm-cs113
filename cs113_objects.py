#!/usr/bin/env python3
"""CS-113 trays and objects in Gazebo (start cs113 gz_sim first).

  cs113 ad_bx NAME [X Y]        add an open tray, inner 14 x 14 cm, walls 3.5 cm (default: drop point)
  cs113 ad_obj NAME [X Y]       add an orange object, 4 x 4 x 4 cm (default: pick point)
  cs113 obj_sz X Y Z            resize the last object, sizes in cm, e.g. 1 2 1
  cs113 obj_sz NAME X Y Z       resize a named object

Using a name again moves (re-creates) that tray or object. Trays and objects are scene items:
cs113 demo moves the green target_cube and drops it into a tray that sits on the drop point.
End-effector limits: the gripper opens 50 mm, so the smallest horizontal side must be <= 4 cm
to be graspable; other horizontal side <= 8 cm (palm width); height <= 6 cm (finger length);
every side >= 0.5 cm. Restarting cs113 gz_sim removes all added trays and objects.
"""
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time

STATE = Path.home() / ".cs113_objects.json"
POINTS = Path.home() / ".cs113_points.json"
WORLD = "/world/cs113_world"
RESERVED = {"target_cube", "cs113_arm", "ground_plane", "sun"}
NEAREST, FARTHEST = 0.20, 0.60          # metres from the base centre (base is 26 x 26 cm)
CUBE_R = 0.0283                         # half diagonal of the 4 cm green cube (m)
TRAY_HALF, TRAY_INNER = 0.075, 0.07     # tray outer / inner half width (m)


def fail(message):
    print(message)
    sys.exit(1)


def load(path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def save(path, data):
    path.write_text(json.dumps(data) + "\n", encoding="utf-8")


def gz_service(service, reqtype, req):
    out = subprocess.run(["gz", "service", "-s", service, "--reqtype", reqtype,
                          "--reptype", "gz.msgs.Boolean", "--timeout", "8000", "--req", req],
                         capture_output=True, text=True, timeout=20)
    return "true" in out.stdout, out.stdout + out.stderr


def live_models():
    """Names of the models in the running world (empty when Gazebo is not running)."""
    out = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=20).stdout
    return set(re.findall(r"^\s*-\s*(\S+)\s*$", out, flags=re.M))


def model_xy(name):
    """Live (x, y) of a model in Gazebo, or None."""
    out = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True, timeout=20).stdout
    found = re.findall(r"\[\s*([-0-9.e+]+)\s+([-0-9.e+]+)\s+([-0-9.e+]+)\s*\]", out.split("Pose", 1)[-1])
    return (float(found[0][0]), float(found[0][1])) if found else None


def footprint(size_cm):
    """Half diagonal of an object's footprint (m)."""
    return math.hypot(size_cm[0], size_cm[1]) / 200


def clear_spot(name, x, y, data, radius=None):
    """Refuse a spot that would overlap the green cube or another added object.

    radius: footprint radius of a new object; None for a tray (things may sit fully inside a tray,
    but not under its walls).
    """
    others = []
    cube = model_xy("target_cube")
    if cube:
        others.append(("The green cube", cube, CUBE_R, "cs113 demo or cs113 rst moves it"))
    live = live_models()
    for other, info in data["objects"].items():
        if other != name and other in live:
            xy = model_xy(other) or tuple(info["pos"])
            others.append((f"Object {other}", xy, footprint(info["size_cm"]), f"cs113 ad_obj {other} X Y moves it"))
    for label, (ox, oy), r, hint in others:
        gap = math.hypot(ox - x, oy - y)
        if radius is None:
            inside = max(abs(ox - x), abs(oy - y)) + r <= TRAY_INNER
            blocked = not inside and gap < TRAY_HALF * math.sqrt(2) + r
        else:
            blocked = gap < radius + r + 0.005
        if blocked:
            fail(f"{label} is in the way ({100 * gap:.0f} cm from x={x} y={y}). "
                 f"Give another X Y, or move it first ({hint}).")


def wait_until(condition, seconds=6.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.3)
    return False


def remove(name):
    if name in live_models():
        gz_service(WORLD + "/remove", "gz.msgs.Entity", f'name: "{name}", type: MODEL')
        if not wait_until(lambda: name not in live_models()):
            fail(f"Could not remove the old '{name}'. Is cs113 gz_sim running?")


def spawn(name, sdf, x, y, z):
    if "cs113_arm" not in live_models():
        fail("Gazebo is not running. Start it first: cs113 gz_sim")
    remove(name)
    escaped = sdf.replace("\\", "\\\\").replace('"', '\\"').replace("\n", " ")
    req = (f'sdf: "{escaped}", name: "{name}", allow_renaming: false, '
           f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1.0}}}}')
    ok, out = gz_service(WORLD + "/create", "gz.msgs.EntityFactory", req)
    if not ok or not wait_until(lambda: name in live_models()):
        fail("Spawn failed. Is cs113 gz_sim running?\n" + out)


def box_sdf(name, sx, sy, sz, color):
    mass = max(0.01, 500 * sx * sy * sz)          # ~500 kg/m3 (wood), at least 10 g
    ixx, iyy, izz = (mass * (a * a + b * b) / 12 for a, b in ((sy, sz), (sx, sz), (sx, sy)))
    return f"""<sdf version="1.8"><model name="{name}"><link name="link">
<inertial><mass>{mass:.4f}</mass><inertia><ixx>{ixx:.3e}</ixx><ixy>0</ixy><ixz>0</ixz>
<iyy>{iyy:.3e}</iyy><iyz>0</iyz><izz>{izz:.3e}</izz></inertia></inertial>
<collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
<visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>
</link></model></sdf>"""


def tray_sdf(name):
    # Open static tray: outer 15 x 15 cm, inner 14 x 14 cm, floor 0.5 cm, walls 3.5 cm high.
    # Wide enough for the largest allowed object (8 x 4 x 6 cm) and for the open fingers.
    parts = []

    def wall(n, x, y, z, sx, sy, sz):
        parts.append(f"""<collision name="c{n}"><pose>{x} {y} {z} 0 0 0</pose>
<geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
<visual name="v{n}"><pose>{x} {y} {z} 0 0 0</pose>
<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>0.25 0.45 0.85 1</ambient><diffuse>0.25 0.45 0.85 1</diffuse></material></visual>""")
    wall(0, 0, 0, 0.0025, 0.15, 0.15, 0.005)          # floor
    wall(1, 0.0725, 0, 0.0175, 0.005, 0.15, 0.035)    # +x wall
    wall(2, -0.0725, 0, 0.0175, 0.005, 0.15, 0.035)   # -x wall
    wall(3, 0, 0.0725, 0.0175, 0.15, 0.005, 0.035)    # +y wall
    wall(4, 0, -0.0725, 0.0175, 0.15, 0.005, 0.035)   # -y wall
    return f"""<sdf version="1.8"><model name="{name}"><static>true</static>
<link name="link">{"".join(parts)}</link></model></sdf>"""


def check_name(name):
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,30}", name):
        fail(f"Bad name '{name}': use letters, digits, _ or - (for example bin1, obj1).")
    if name in RESERVED:
        fail(f"'{name}' belongs to the simulation. Choose another name, for example obj1.")


def position(which, args, index):
    """X Y from the command line, else the saved pick (p) or drop (d) point."""
    if len(args) > index + 1:
        try:
            x, y = float(args[index]), float(args[index + 1])
        except ValueError:
            fail("X and Y must be numbers in metres, for example 0.26 0")
    elif len(args) == index + 1:
        fail("Give both X and Y, or neither.")
    else:
        points = load(POINTS, {"p": [0.26, 0.0, 0.0], "d": [0.0, 0.26, 0.0]})
        x, y = points[which][0], points[which][1]
    r = math.hypot(x, y)
    if not NEAREST <= r <= FARTHEST:
        fail(f"x={x} y={y} is {r:.2f} m from the base; use {NEAREST:.2f} to {FARTHEST:.2f} m "
             "(closer would hit the robot base).")
    return x, y


def check_size(sx, sy, sz):
    # sizes in cm
    if min(sx, sy, sz) < 0.5:
        fail("Too small: minimum side is 0.5 cm.")
    if min(sx, sy) > 4:
        fail(f"Too wide to grasp: smallest horizontal side is {min(sx, sy):g} cm, "
             "gripper limit is 4 cm (50 mm opening).")
    if max(sx, sy) > 8:
        fail(f"Too long: largest horizontal side is {max(sx, sy):g} cm, palm limit is 8 cm.")
    if sz > 6:
        fail(f"Too tall: height {sz:g} cm, finger limit is 6 cm.")


def state():
    data = load(STATE, {})
    data.setdefault("objects", {})
    data.setdefault("boxes", {})
    data.setdefault("last", None)
    return data


def ad_bx(args):
    if not args:
        fail("Use: cs113 ad_bx NAME [X Y]")
    name = args[0]
    check_name(name)
    x, y = position("d", args, 1)
    data = state()
    clear_spot(name, x, y, data)
    spawn(name, tray_sdf(name), x, y, 0)
    data["boxes"][name] = [x, y]
    data["objects"].pop(name, None)
    save(STATE, data)
    print(f"Box '{name}' added at x={x} y={y}: open tray, inner 14x14 cm, walls 3.5 cm.")
    print("It fits the largest allowed object. cs113 demo drops into it when it is on the drop point.")


def ad_obj(args):
    if not args:
        fail("Use: cs113 ad_obj NAME [X Y]")
    name = args[0]
    check_name(name)
    x, y = position("p", args, 1)
    data = state()
    size = data["objects"].get(name, {}).get("size_cm", [4, 4, 4])
    sx, sy, sz = (s / 100 for s in size)
    clear_spot(name, x, y, data, footprint(size))
    spawn(name, box_sdf(name, sx, sy, sz, "0.9 0.45 0.15"), x, y, sz / 2)
    data["objects"][name] = {"size_cm": size, "pos": [x, y]}
    data["boxes"].pop(name, None)
    data["last"] = name
    save(STATE, data)
    print(f"Object '{name}' added at x={x} y={y}, size {size[0]:g}x{size[1]:g}x{size[2]:g} cm.")
    print("Resize it: cs113 obj_sz X Y Z   (cm, e.g. cs113 obj_sz 1 2 1)")


def obj_sz(args):
    data = state()
    if len(args) == 4:
        name, values = args[0], args[1:]
    elif len(args) == 3:
        name, values = data.get("last"), args
        if not name:
            fail("No object yet. First: cs113 ad_obj NAME")
    else:
        fail("Use: cs113 obj_sz X Y Z   or   cs113 obj_sz NAME X Y Z   (cm)")
    check_name(name)
    if name not in data["objects"] or name not in live_models():
        fail(f"No object named '{name}' in Gazebo. Add it first: cs113 ad_obj {name}")
    try:
        sx, sy, sz = (float(v) for v in values)
    except ValueError:
        fail("Sizes must be numbers in cm, for example: cs113 obj_sz 1 2 1")
    check_size(sx, sy, sz)
    x, y = data["objects"][name]["pos"]
    clear_spot(name, x, y, data, footprint([sx, sy]))
    spawn(name, box_sdf(name, sx / 100, sy / 100, sz / 100, "0.9 0.45 0.15"), x, y, sz / 200)
    data["objects"][name] = {"size_cm": [sx, sy, sz], "pos": [x, y]}
    data["last"] = name
    save(STATE, data)
    print(f"Object '{name}' resized to {sx:g} x {sy:g} x {sz:g} cm at x={x} y={y}.")


if __name__ == "__main__":
    command = sys.argv[1] if len(sys.argv) > 1 else ""
    try:
        if command == "ad_bx":
            ad_bx(sys.argv[2:])
        elif command == "ad_obj":
            ad_obj(sys.argv[2:])
        elif command == "obj_sz":
            obj_sz(sys.argv[2:])
        else:
            print("Use: ad_bx NAME [X Y] | ad_obj NAME [X Y] | obj_sz [NAME] X Y Z")
    except (OSError, subprocess.TimeoutExpired) as error:
        fail(f"CS-113: {error}")
