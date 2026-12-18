"""Offline validation of the cs113_arm_description package (no ROS needed).

Run with the system Python and the private libs in _tools/pylibs:
    python _tools/validate_ros_package.py
"""
import json
import math
import os
import py_compile
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2_ws" / "src" / "cs113_arm_description"
sys.path.insert(0, str(ROOT / "_tools" / "pylibs"))

# xacro resolves $(find pkg) through ament_index_python: provide a stand-in that points at the source package
fake = types.ModuleType("ament_index_python")
fake_packages = types.ModuleType("ament_index_python.packages")


class PackageNotFoundError(KeyError):
    pass


def get_package_share_directory(name):
    if name == "cs113_arm_description":
        return str(PKG)
    raise PackageNotFoundError(name)


fake_packages.get_package_share_directory = get_package_share_directory
fake_packages.PackageNotFoundError = PackageNotFoundError
fake.packages = fake_packages
sys.modules["ament_index_python"] = fake
sys.modules["ament_index_python.packages"] = fake_packages

import numpy as np  # noqa: E402
import xacro  # noqa: E402
import yaml  # noqa: E402
import yourdfpy  # noqa: E402

report = {"ok": True, "checks": []}


def check(name, condition, detail=""):
    report["checks"].append({"check": name, "pass": bool(condition), "detail": detail})
    if not condition:
        report["ok"] = False


def mesh_handler(fname):
    if fname.startswith("package://cs113_arm_description/"):
        return str(PKG / fname[len("package://cs113_arm_description/"):])
    if fname.startswith("file://"):
        return fname[len("file://"):]
    return fname


expanded = {}
for mode in ("none", "mock", "gz", "classic"):
    try:
        doc = xacro.process_file(str(PKG / "urdf" / "cs113_arm.urdf.xacro"), mappings={"sim_mode": mode})
        text = doc.toprettyxml(indent="  ")
        expanded[mode] = text
        out = ROOT / "_tools" / "expanded" / ("cs113_arm_%s.urdf" % mode)
        out.parent.mkdir(exist_ok=True)
        out.write_text(text, encoding="utf-8")
        check("xacro expands (sim_mode=%s)" % mode, True, str(out))
    except Exception as exc:  # pragma: no cover
        check("xacro expands (sim_mode=%s)" % mode, False, repr(exc))

for mode, text in expanded.items():
    root = ET.fromstring(text)
    links = [l.get("name") for l in root.findall("link")]
    joints = root.findall("joint")
    movable = [j for j in joints if j.get("type") in ("revolute", "prismatic", "continuous")]
    check("link count (%s)" % mode, len(links) == 10, str(links))
    check("movable joints (%s)" % mode, len(movable) == 7, str([j.get("name") for j in movable]))
    meshes = [m.get("filename") for m in root.iter("mesh")]
    missing = [m for m in meshes if not Path(mesh_handler(m)).is_file()]
    check("all mesh files exist (%s)" % mode, not missing and len(meshes) == 32, "%d meshes, missing %s" % (len(meshes), missing[:3]))
    if mode == "none":
        actuation = json.loads((ROOT / "CAD_Redesign" / "design_parameters.json").read_text())["joint_actuation"]
        wrong = []
        for j in movable:
            key = "finger_joints" if "finger" in j.get("name") else j.get("name")
            limit = j.find("limit")
            if abs(float(limit.get("effort")) - actuation[key]["effort"]) > 1e-6 or abs(float(limit.get("velocity")) - actuation[key]["velocity"]) > 1e-6:
                wrong.append(j.get("name"))
        check("URDF effort/velocity = catalogue actuator data", not wrong,
              "; ".join("%s %s N(m) %s /s" % (j.get("name"), j.find("limit").get("effort"), j.find("limit").get("velocity")) for j in movable))
        stems = sorted({Path(m).stem for m in meshes})
        expected_parts = {"CS113_Stepper_17HS15-1684S-PG5", "CS113_Stepper_17HS19-1684S-PG19", "CS113_Stepper_17HS08-1004S", "CS113_Servo_MG996R"}
        check("catalogue actuator meshes used, no placeholders", expected_parts <= set(stems) and not any("NEMA17" in s or "Servo_Standard" in s for s in stems), str(stems))
    rc = root.findall("ros2_control")
    if mode == "none":
        check("no ros2_control block for RViz-only", not rc)
    else:
        plugin = rc[0].find("hardware/plugin").text if rc else None
        rc_joints = [j.get("name") for j in rc[0].findall("joint")] if rc else []
        expected = {"mock": "mock_components/GenericSystem", "gz": "gz_ros2_control/GazeboSimSystem",
                    "classic": "gazebo_ros2_control/GazeboSystem"}[mode]
        check("ros2_control hardware plugin (%s)" % mode, plugin == expected, str(plugin))
        check("ros2_control joints (%s)" % mode, len(rc_joints) == 7, str(rc_joints))
        urdf_limits = {j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper"))) for j in movable}
        # in the physics simulators the finger joint stops sit 1 mm beyond the commanded 0..25 mm travel
        # (DART pins a position-controlled joint that rests on its own limit); everything else must match
        overtravel = 0.001 if mode in ("gz", "classic") else 0.0
        mism = []
        for j in rc[0].findall("joint"):
            params = {p.get("name"): float(p.text) for p in j.find("command_interface").findall("param")}
            lo, hi = urdf_limits[j.get("name")]
            margin = overtravel if "finger" in j.get("name") else 0.0
            if abs(params["min"] - margin - lo) > 1e-4 or abs(params["max"] + margin - hi) > 1e-4:
                mism.append(j.get("name"))
        check("ros2_control limits == URDF limits (%s%s)" % (mode, ", fingers 1 mm over-travel" if overtravel else ""),
              not mism, str(mism))
        finger_stops = {name: urdf_limits[name] for name in ("left_finger_joint", "right_finger_joint")}
        expected_stops = (-overtravel, 0.025 + overtravel)
        check("finger joint stops (%s)" % mode,
              all(abs(lo - expected_stops[0]) < 1e-9 and abs(hi - expected_stops[1]) < 1e-9 for lo, hi in finger_stops.values()),
              str(finger_stops))
    plugins = [p.get("filename") for g in root.findall("gazebo") for p in g.findall("plugin")]
    if mode == "gz":
        check("gz_ros2_control system plugin present", plugins == ["gz_ros2_control-system"], str(plugins))
    elif mode == "classic":
        check("gazebo_ros2_control plugin present", plugins == ["libgazebo_ros2_control.so"], str(plugins))
    else:
        check("no gazebo plugin (%s)" % mode, not plugins, str(plugins))

# Kinematics / inertia with a URDF library
robot = yourdfpy.URDF.load(str(ROOT / "_tools" / "expanded" / "cs113_arm_none.urdf"), filename_handler=mesh_handler,
                           load_meshes=False, build_scene_graph=True)
check("URDF validates (yourdfpy)", robot.validate(), "")
names = robot.actuated_joint_names
check("actuated joints order", names == ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint",
                                         "left_finger_joint", "right_finger_joint"], str(names))
expected_tcp = {
    "home": ([0, 0, 0, 0, 0], [0.0, 0.0, 0.6711]),
    "grasp": ([0.0, 1.4983, 1.1230, 0.5203, 0.0], [0.26, 0.0, 0.032]),
    "place": ([1.5708, 1.4882, 1.1319, 0.5215, 0.0], [0.0, 0.26, 0.034]),
}
for label, (q, tcp) in expected_tcp.items():
    robot.update_cfg(np.array(list(q) + [0.0, 0.0], dtype=float))
    T = robot.get_transform("tool0", "world")
    err = float(np.linalg.norm(T[:3, 3] - np.array(tcp)))
    check("FK tool0 %s" % label, err < 0.002, "tcp=%s err=%.4f m" % (np.round(T[:3, 3], 4).tolist(), err))
robot.update_cfg(np.array([0, 0, 0, 0, 0, 0.02, 0.02], dtype=float))
left = robot.get_transform("left_finger_link", "gripper_base_link")[:3, 3]
right = robot.get_transform("right_finger_link", "gripper_base_link")[:3, 3]
check("fingers open symmetrically (+y left, -y right)", abs(left[1] - 0.02) < 1e-9 and abs(right[1] + 0.02) < 1e-9, "%s %s" % (left, right))

total = 0.0
for link in robot.robot.links:
    if link.inertial is None:
        continue
    m = link.inertial.mass
    I = link.inertial.inertia
    ev = np.linalg.eigvalsh(I)
    total += m
    check("inertia valid %s" % link.name, m > 0 and ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-6), "m=%.4f eig=%s" % (m, np.round(ev, 9).tolist()))
check("total mass plausible", 4.0 < total < 6.0, "%.3f kg" % total)

# Plain URDF consistency
plain = yourdfpy.URDF.load(str(PKG / "urdf" / "cs113_arm.urdf"), filename_handler=mesh_handler, load_meshes=False)
check("plain URDF validates", plain.validate(), "")

# Other files
for rel in ("worlds/cs113_world.sdf", "worlds/cs113_world_classic.world", "package.xml"):
    try:
        ET.parse(PKG / rel)
        check("XML well-formed %s" % rel, True)
    except ET.ParseError as exc:
        check("XML well-formed %s" % rel, False, str(exc))
for rel in ("config/controllers.yaml", "rviz/cs113_arm.rviz"):
    try:
        data = yaml.safe_load((PKG / rel).read_text())
        check("YAML parses %s" % rel, isinstance(data, dict))
    except Exception as exc:
        check("YAML parses %s" % rel, False, repr(exc))
ctrl = yaml.safe_load((PKG / "config/controllers.yaml").read_text())
arm_joints = ctrl["arm_controller"]["ros__parameters"]["joints"]
grip_joints = ctrl["gripper_controller"]["ros__parameters"]["joints"]
check("controller joints match URDF", arm_joints + grip_joints == names, str(arm_joints + grip_joints))
for rel in ("launch/display.launch.py", "launch/gazebo.launch.py", "launch/gazebo_classic.launch.py",
            "launch/mock_control.launch.py", "scripts/arm_demo.py", "scripts/cube_task.py",
            "tools/generate_from_cad.py"):
    try:
        py_compile.compile(str(PKG / rel), doraise=True)
        check("python compiles %s" % rel, True)
    except py_compile.PyCompileError as exc:
        check("python compiles %s" % rel, False, str(exc))
crlf = [str(p.relative_to(PKG)) for p in PKG.rglob("*") if p.is_file() and p.suffix in (".py", ".xacro", ".urdf", ".yaml", ".xml", ".sdf", ".world", ".rviz", ".txt", ".md")
        and b"\r\n" in p.read_bytes()]
check("LF line endings everywhere", not crlf, str(crlf))
check("demo script has shebang", (PKG / "scripts/arm_demo.py").read_bytes().startswith(b"#!/usr/bin/env python3\n"))
check("cube task script has shebang", (PKG / "scripts/cube_task.py").read_bytes().startswith(b"#!/usr/bin/env python3\n"))
check("cube task script installed", "scripts/cube_task.py" in (PKG / "CMakeLists.txt").read_text())

out = ROOT / "_tools" / "validation_report.json"
out.write_text(json.dumps(report, indent=2))
failed = [c for c in report["checks"] if not c["pass"]]
print("checks: %d, failed: %d" % (len(report["checks"]), len(failed)))
for c in failed:
    print("FAIL", c["check"], c["detail"])
for c in report["checks"]:
    if c["check"].startswith("FK") or c["check"].startswith("total") or c["check"].startswith("ros2_control hardware"):
        print("ok  ", c["check"], c["detail"])
