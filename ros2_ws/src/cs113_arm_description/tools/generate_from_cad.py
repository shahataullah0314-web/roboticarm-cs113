#!/usr/bin/env python3
"""Generate the CS-113 robot description from the SOLIDWORKS redesign.

Inputs (CAD side, produced by the SOLIDWORKS export step):
  CAD_Redesign/design_parameters.json                       kinematics, limits, colours
  CAD_Redesign/_build/reports/mass_properties.json          SOLIDWORKS mass properties per part
  CAD_Redesign/_build/reports/assembly_placements_zero_pose.json   component placements (zero pose)
  CAD_Redesign/_build/stl_sw_mm/*.STL                       part meshes, SOLIDWORKS frame, mm
  meshes/visual/*.dae and CS113_Actuator_labels.png        preserved motor display assets
Outputs (this package):
  meshes/visual/*.stl, meshes/collision/*.stl   (ROS frame: X fwd, Y left, Z up; metres)
  urdf/cs113_arm.urdf.xacro, urdf/cs113_arm.urdf, config/model_summary.json
Frame convention: p_ros = Rx(+90 deg) * p_sw  (SOLIDWORKS Y-up -> ROS Z-up).
SOLIDWORKS products of inertia are positive integrals; the URDF tensor uses ixy = -Lxy (checked against the meshes).
"""
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

PKG = Path(__file__).resolve().parents[1]
PROJECT = PKG.parents[2]
CAD = PROJECT / "CAD_Redesign"
C = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)
MM = 1e-3

# Gazebo's DART engine keeps a position-commanded joint that rests on (or a rounding error past)
# its own limit pinned there: the velocity servo used by gz_ros2_control is ignored while the
# limit constraint is active. A finger closed onto a 0 mm stop therefore never reopens. In the
# physics simulators the finger joint stops sit this far beyond the commanded travel; the
# controllers and ros2_control interfaces still use exactly finger_joint_mm.
FINGER_SIM_OVERTRAVEL_MM = 1.0



# Textured visuals are exported separately from the saved SOLIDWORKS display
# surfaces. Do not replace them by single-colour exports of the mass proxies.
TEXTURED_PARTS = {
    'CS113_Servo_MG996R',
    'CS113_Stepper_17HS19-1684S-PG19',
    'CS113_Stepper_17HS15-1684S-PG5',
    'CS113_Stepper_17HS08-1004S',
}


# Links with multiple visuals must not mix a default URDF paint with embedded
# actuator textures. Give all their visual meshes their own native material.
PAINTED_PARTS = {
    'CS113_Base', 'CS113_Waist_Bearing', 'CS113_Turret', 'CS113_Upper_Arm',
    'CS113_Forearm', 'CS113_Wrist', 'CS113_Gripper_Palm',
}


def write_link_visual(part, rgb):
    """Package the original ROS-frame triangles in a self-coloured COLLADA."""
    directory = PKG / 'meshes/visual'
    xyz = read_stl(directory / (part + '.stl'))
    normals = np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    if np.any(lengths == 0):
        raise ValueError('Zero-area triangle in ' + part)
    normals /= lengths[:, None]
    points, ids = np.unique(xyz.reshape(-1, 3), axis=0, return_inverse=True)
    directions, normal_ids = np.unique(np.round(normals, 7), axis=0, return_inverse=True)
    indices = np.column_stack((ids.reshape(-1), np.repeat(normal_ids.reshape(-1), 3)))

    def source(sid, values):
        names = ''.join(f'<param name="{axis}" type="float"/>' for axis in 'XYZ')
        numbers = ' '.join(format(value, '.10g') for value in values.ravel())
        return (f'<source id="{sid}"><float_array id="{sid}-a" count="{values.size}">'
                f'{numbers}</float_array><technique_common><accessor source="#{sid}-a" '
                f'count="{len(values)}" stride="3">{names}</accessor></technique_common></source>')

    diffuse = ' '.join(format(float(v), '.5g') for v in rgb[:3]) + ' 1'
    ambient = ' '.join(format(float(v) * 0.55, '.5g') for v in rgb[:3]) + ' 1'
    faces = ' '.join(str(n) for n in indices.ravel())
    finish = part + '-paint'
    metal = part in ('CS113_Base', 'CS113_Waist_Bearing')
    reflection = '0.19 0.19 0.19 1' if metal else '0.055 0.055 0.055 1'
    xml = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><contributor><authoring_tool>CS-113 native material transfer</authoring_tool></contributor>
    <created>2026-12-17T13:51:00Z</created><modified>2026-12-17T13:51:00Z</modified>
    <unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_effects><effect id="{finish}-fx"><profile_COMMON><technique sid="common"><phong>
    <emission><color>0 0 0 1</color></emission><ambient><color>{ambient}</color></ambient>
    <diffuse><color>{diffuse}</color></diffuse><specular><color>{reflection}</color></specular>
    <shininess><float>24</float></shininess>
  </phong></technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="{finish}" name="{finish}"><instance_effect url="#{finish}-fx"/></material></library_materials>
  <library_geometries><geometry id="{part}-mesh" name="{part}"><mesh>
    {source('xyz', points)}
    {source('normals', directions)}
    <vertices id="verts"><input semantic="POSITION" source="#xyz"/></vertices>
    <triangles count="{len(xyz)}" material="{finish}"><input semantic="VERTEX" source="#verts" offset="0"/>
    <input semantic="NORMAL" source="#normals" offset="1"/><p>{faces}</p></triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="Scene" name="Scene"><node id="{part}-node" name="{part}">
    <instance_geometry url="#{part}-mesh"><bind_material><technique_common>
    <instance_material symbol="{finish}" target="#{finish}"/></technique_common></bind_material></instance_geometry>
  </node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""
    (directory / (part + '.dae')).write_text(xml, encoding='utf-8')

def read_stl(path):
    data = path.read_bytes()
    count = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + count * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(np.float64)


def write_stl(path, tris, title):
    tris = np.asarray(tris, dtype=np.float64)
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, lengths, out=np.zeros_like(normals), where=lengths > 0)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"] = normals
    rec["v"] = tris
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(title.encode().ljust(80, b" ")[:80] + struct.pack("<I", len(tris)) + rec.tobytes())


def convex_hull(tris):
    points = np.unique(np.round(tris.reshape(-1, 3), 7), axis=0)
    hull = ConvexHull(points)
    faces = points[hull.simplices]
    centre = points.mean(axis=0)
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    flip = np.einsum("ij,ij->i", normals, faces[:, 0] - centre) < 0
    faces[flip] = faces[flip][:, [0, 2, 1]]
    return faces


def rpy_from_matrix(R):
    if abs(R[2, 0]) < 1.0 - 1e-9:
        return math.atan2(R[2, 1], R[2, 2]), math.asin(-R[2, 0]), math.atan2(R[1, 0], R[0, 0])
    if R[2, 0] <= -1.0 + 1e-9:
        return math.atan2(R[0, 1], R[0, 2]), math.pi / 2, 0.0
    return math.atan2(-R[0, 1], -R[0, 2]), -math.pi / 2, 0.0


def fmt(values, digits=6):
    out = []
    for value in values:
        v = round(float(value), digits)
        out.append("0" if v == 0 else ("%.*f" % (digits, v)).rstrip("0").rstrip("."))
    return " ".join(out)


def main():
    params = json.loads((CAD / "design_parameters.json").read_text())
    mass = json.loads((CAD / "_build/reports/mass_properties.json").read_text())
    place = {p["name"]: p for p in json.loads((CAD / "_build/reports/assembly_placements_zero_pose.json").read_text())}
    K = params["kinematics"]
    colours = params["colors_rgb"]
    lim = params["joint_limits_deg"]
    act = params["joint_actuation"]       # effort / velocity of the real actuators (catalogue data)

    for filename in ['CS113_Actuator_labels.png'] + [name + '.dae' for name in TEXTURED_PARTS]:
        if not (PKG / 'meshes/visual' / filename).is_file():
            sys.exit('Missing actuator artwork: ' + filename)

    # 1) meshes in the ROS frame (metres) + convex-hull collision meshes
    source_meshes = sorted((CAD / "_build/stl_sw_mm").glob("*.STL"))
    if "--descriptions-only" in sys.argv:
        source_meshes = []
    for stl in source_meshes:
        tris = (read_stl(stl).reshape(-1, 3) @ C.T * MM).reshape(-1, 3, 3)
        write_stl(PKG / "meshes/visual" / (stl.stem + ".stl"), tris, "CS113 arm visual mesh (ROS frame, metres)")
        write_stl(PKG / "meshes/collision" / (stl.stem + ".stl"), convex_hull(tris), "CS113 arm convex-hull collision (metres)")

    for part in sorted(PAINTED_PARTS):
        write_link_visual(part, colours[part])

    # 2) link frames (SOLIDWORKS assembly coordinates at the zero pose; all axis-aligned)
    H, L1, L2, L3, d5, tcp = (K[k] * MM for k in ("base_height_waist_plane", "L1_waist_to_shoulder", "L2_shoulder_to_elbow",
                                                   "L3_elbow_to_wrist_pitch", "d5_wrist_pitch_to_roll_flange", "d6_roll_flange_to_tcp"))
    origin = {"base_link": np.zeros(3)}
    origin["turret_link"] = origin["base_link"] + [0, H, 0]
    origin["upper_arm_link"] = origin["turret_link"] + [0, L1, 0]
    origin["forearm_link"] = origin["upper_arm_link"] + [0, L2, 0]
    origin["wrist_link"] = origin["forearm_link"] + [0, L3, 0]
    origin["gripper_base_link"] = origin["wrist_link"] + [0, d5, 0]
    members = {
        # waist gear motor hangs from the base top plate; its shaft drives the turret hub
        "base_link": ["CS113_Base-1", "CS113_Waist_Bearing-1", "CS113_Stepper_17HS15-1684S-PG5-1"],
        # dual shoulder drive: one 17HS19-1684S-PG19 on each turret cheek
        "turret_link": ["CS113_Turret-1", "CS113_Stepper_17HS19-1684S-PG19-1", "CS113_Stepper_17HS19-1684S-PG19-2"],
        "upper_arm_link": ["CS113_Upper_Arm-1", "CS113_Stepper_17HS19-1684S-PG19-3"],
        "forearm_link": ["CS113_Forearm-1", "CS113_Servo_MG996R-1"],
        "wrist_link": ["CS113_Wrist-1", "CS113_Stepper_17HS08-1004S-1"],
        "gripper_base_link": ["CS113_Gripper_Palm-1", "CS113_Servo_MG996R-2"],
    }

    def part_inertial(part):
        m = mass[part]["mass_kg"]
        L = np.array(mass[part]["inertia_com_kgm2"]).reshape(3, 3)
        I_sw = np.array([[L[0, 0], -L[0, 1], -L[0, 2]], [-L[1, 0], L[1, 1], -L[1, 2]], [-L[2, 0], -L[2, 1], L[2, 2]]])
        return m, C @ np.array(mass[part]["com_m"]), C @ I_sw @ C.T

    links = {}
    for link, comps in members.items():
        visuals, items = [], []
        for name in comps:
            p = place[name]
            R_ros = C @ np.array(p["R_rows"]).T @ C.T
            t_ros = C @ (np.array(p["t_m"]) - origin[link])
            visuals.append((p["part"], t_ros, rpy_from_matrix(R_ros)))
            m, com, I = part_inertial(p["part"])
            items.append((m, R_ros @ com + t_ros, R_ros @ I @ R_ros.T))
        links[link] = (visuals, items)
    finger = part_inertial("CS113_Gripper_Finger")
    links["left_finger_link"] = ([("CS113_Gripper_Finger", np.zeros(3), (0.0, 0.0, 0.0))], [finger])
    links["right_finger_link"] = ([("CS113_Gripper_Finger", np.zeros(3), (0.0, 0.0, 0.0))], [finger])

    inertials = {}
    for link, (visuals, items) in links.items():
        M = sum(i[0] for i in items)
        com = sum(i[0] * i[1] for i in items) / M
        I = np.zeros((3, 3))
        for m, c, Ii in items:
            d = c - com
            I += Ii + m * (d @ d * np.eye(3) - np.outer(d, d))
        eig = np.linalg.eigvalsh(I)
        if eig.min() <= 0 or eig[0] + eig[1] < eig[2] * (1 - 1e-9):
            sys.exit("invalid inertia for " + link)
        inertials[link] = (M, com, I)

    r = math.radians

    def ev(joint):
        return act[joint]["effort"], act[joint]["velocity"]

    joints = [
        ("waist_joint", "revolute", "base_link", "turret_link", (0, 0, H), (0, 0, 0), (0, 0, 1), r(lim["waist_joint"][0]), r(lim["waist_joint"][1]), *ev("waist_joint"), 0.3, 0.02),
        ("shoulder_joint", "revolute", "turret_link", "upper_arm_link", (0, 0, L1), (0, 0, 0), (0, 1, 0), r(lim["shoulder_joint"][0]), r(lim["shoulder_joint"][1]), *ev("shoulder_joint"), 0.5, 0.05),
        ("elbow_joint", "revolute", "upper_arm_link", "forearm_link", (0, 0, L2), (0, 0, 0), (0, 1, 0), r(lim["elbow_joint"][0]), r(lim["elbow_joint"][1]), *ev("elbow_joint"), 0.3, 0.03),
        ("wrist_pitch_joint", "revolute", "forearm_link", "wrist_link", (0, 0, L3), (0, 0, 0), (0, 1, 0), r(lim["wrist_pitch_joint"][0]), r(lim["wrist_pitch_joint"][1]), *ev("wrist_pitch_joint"), 0.05, 0.01),
        ("wrist_roll_joint", "revolute", "wrist_link", "gripper_base_link", (0, 0, d5), (0, 0, 0), (0, 0, 1), r(lim["wrist_roll_joint"][0]), r(lim["wrist_roll_joint"][1]), *ev("wrist_roll_joint"), 0.01, 0.005),
        ("left_finger_joint", "prismatic", "gripper_base_link", "left_finger_link", (0, 0, 0), (0, 0, 0), (0, 1, 0), lim["finger_joint_mm"][0] * MM, lim["finger_joint_mm"][1] * MM, *ev("finger_joints"), 1.0, 0.1),
        ("right_finger_joint", "prismatic", "gripper_base_link", "right_finger_link", (0, 0, 0), (0, 0, math.pi), (0, 1, 0), lim["finger_joint_mm"][0] * MM, lim["finger_joint_mm"][1] * MM, *ev("finger_joints"), 1.0, 0.1),
    ]

    def material_name(part):
        return "cs113_" + part.replace("CS113_", "").lower()

    def body(mesh_prefix, xacro=False):
        out = []
        for part, rgb in colours.items():
            if part.startswith("CS113_") and part not in TEXTURED_PARTS | PAINTED_PARTS:
                out.append('  <material name="%s"><color rgba="%s 1"/></material>' % (material_name(part), fmt(rgb, 3)))
        out.append('')
        out.append('  <link name="world"/>')
        out.append('  <joint name="world_to_base" type="fixed">')
        out.append('    <parent link="world"/>')
        out.append('    <child link="base_link"/>')
        out.append('    <origin xyz="0 0 0" rpy="0 0 0"/>')
        out.append('  </joint>')
        for link in ["base_link", "turret_link", "upper_arm_link", "forearm_link", "wrist_link", "gripper_base_link", "left_finger_link", "right_finger_link"]:
            visuals, _ = links[link]
            M, com, I = inertials[link]
            out.append('')
            out.append('  <link name="%s">' % link)
            out.append('    <inertial>')
            out.append('      <origin xyz="%s" rpy="0 0 0"/>' % fmt(com))
            out.append('      <mass value="%s"/>' % fmt([M], 5))
            out.append('      <inertia ixx="%s" ixy="%s" ixz="%s" iyy="%s" iyz="%s" izz="%s"/>' % tuple(fmt([v], 9) for v in (I[0, 0], I[0, 1], I[0, 2], I[1, 1], I[1, 2], I[2, 2])))
            out.append('    </inertial>')
            # RViz Jazzy uses link->visual when the current mesh has no URDF
            # material. Put the embedded textures first so that a sibling's
            # single paint colour is not copied onto the motor by RViz.
            for kind in ("visual", "collision"):
                entries = visuals
                if kind == "visual":
                    entries = sorted(visuals, key=lambda item: item[0] not in TEXTURED_PARTS)
                for part, xyz, rpy in entries:
                    out.append('    <%s>' % kind)
                    out.append('      <origin xyz="%s" rpy="%s"/>' % (fmt(xyz), fmt(rpy)))
                    textured = kind == "visual" and part in TEXTURED_PARTS | PAINTED_PARTS
                    suffix = "dae" if textured else "stl"
                    out.append('      <geometry><mesh filename="%s/%s/%s.%s"/></geometry>' % (mesh_prefix, kind, part, suffix))
                    if kind == "visual" and not textured:
                        out.append('      <material name="%s"/>' % material_name(part))
                    out.append('    </%s>' % kind)
            out.append('  </link>')
        for (name, jtype, parent, child, xyz, rpy, axis, lower, upper, effort, velocity, damping, friction) in joints:
            lower_text, upper_text = fmt([lower]), fmt([upper])
            if xacro and jtype == "prismatic":
                lower_text, upper_text = "${finger_lower}", "${finger_upper}"
            out.append('')
            out.append('  <joint name="%s" type="%s">' % (name, jtype))
            out.append('    <parent link="%s"/>' % parent)
            out.append('    <child link="%s"/>' % child)
            out.append('    <origin xyz="%s" rpy="%s"/>' % (fmt(xyz), fmt(rpy)))
            out.append('    <axis xyz="%s"/>' % fmt(axis))
            out.append('    <limit lower="%s" upper="%s" effort="%s" velocity="%s"/>' % (lower_text, upper_text, fmt([effort]), fmt([velocity])))
            out.append('    <dynamics damping="%s" friction="%s"/>' % (fmt([damping]), fmt([friction])))
            out.append('  </joint>')
        out.append('')
        out.append('  <!-- tool centre point: midway along the finger pads -->')
        out.append('  <link name="tool0"/>')
        out.append('  <joint name="tool0_joint" type="fixed">')
        out.append('    <parent link="gripper_base_link"/>')
        out.append('    <child link="tool0"/>')
        out.append('    <origin xyz="0 0 %s" rpy="0 0 0"/>' % fmt([tcp]))
        out.append('  </joint>')
        return "\n".join(out)

    banner = ("<!-- CS-113 5-DOF robotic arm + parallel gripper (redesign). GENERATED by tools/generate_from_cad.py\n"
              "     from the SOLIDWORKS model in CAD_Redesign - edit the CAD/parameters and regenerate, do not hand-edit. -->")
    finger_min, finger_max = lim["finger_joint_mm"]
    overtravel = FINGER_SIM_OVERTRAVEL_MM
    xacro = "\n".join([
        '<?xml version="1.0"?>', banner,
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="cs113_arm">',
        '  <!-- sim_mode: none (RViz only) | mock (ros2_control mock hardware) | gz (Gazebo Fortress/Harmonic) | classic (Gazebo 11) -->',
        '  <xacro:arg name="sim_mode" default="none"/>',
        '  <xacro:property name="sim_mode" value="$(arg sim_mode)"/>',
        '  <xacro:property name="mesh_dir" value="package://cs113_arm_description/meshes"/>',
        '  <xacro:if value="${sim_mode in [\'gz\', \'classic\']}">',
        '    <xacro:property name="mesh_dir" value="file://$(find cs113_arm_description)/meshes"/>',
        '  </xacro:if>',
        '',
        '  <!-- Finger travel: %s..%s mm per finger (controllers command only this range). In Gazebo the joint' % (fmt([finger_min]), fmt([finger_max])),
        '       stops sit %s mm beyond it: DART pins a position-commanded joint that rests on its own limit,' % fmt([overtravel]),
        '       so a finger closed onto a 0 mm stop would never reopen. -->',
        '  <xacro:property name="finger_lower" value="%s"/>' % fmt([finger_min * MM]),
        '  <xacro:property name="finger_upper" value="%s"/>' % fmt([finger_max * MM]),
        '  <xacro:if value="${sim_mode in [\'gz\', \'classic\']}">',
        '    <xacro:property name="finger_lower" value="%s"/>' % fmt([(finger_min - overtravel) * MM]),
        '    <xacro:property name="finger_upper" value="%s"/>' % fmt([(finger_max + overtravel) * MM]),
        '  </xacro:if>',
        '',
        body("${mesh_dir}", xacro=True),
        '',
        '  <xacro:include filename="$(find cs113_arm_description)/urdf/cs113_arm.ros2_control.xacro"/>',
        '  <xacro:include filename="$(find cs113_arm_description)/urdf/cs113_arm.gazebo.xacro"/>',
        '</robot>', ''])
    plain = "\n".join(['<?xml version="1.0"?>', banner.replace("GENERATED", "Plain URDF (no ros2_control) GENERATED"),
                       '<robot name="cs113_arm">', body("package://cs113_arm_description/meshes"), '</robot>', ''])
    (PKG / "urdf").mkdir(exist_ok=True)
    with open(PKG / "urdf/cs113_arm.urdf.xacro", "w", newline="\n") as handle:
        handle.write(xacro)
    with open(PKG / "urdf/cs113_arm.urdf", "w", newline="\n") as handle:
        handle.write(plain)

    if "--descriptions-only" in sys.argv:
        print("Updated plain and Xacro descriptions; refreshed paint, preserved physics and actuator textures.")
        return

    summary = {"links": {k: {"mass_kg": round(v[0], 5), "com_m": [round(x, 6) for x in v[1]],
                             "inertia_kgm2": [[round(x, 9) for x in row] for row in v[2]]} for k, v in inertials.items()},
               "joints": [{"name": j[0], "type": j[1], "parent": j[2], "child": j[3], "xyz": [round(x, 6) for x in j[4]],
                           "rpy": [round(x, 6) for x in j[5]], "axis": list(j[6]), "lower": round(j[7], 6), "upper": round(j[8], 6),
                           "effort": j[9], "velocity": j[10]} for j in joints],
               "tcp_offset_m": tcp}
    (PKG / "config").mkdir(exist_ok=True)
    with open(PKG / "config/model_summary.json", "w", newline="\n") as handle:
        json.dump(summary, handle, indent=2)
    print("generated:", PKG / "urdf/cs113_arm.urdf.xacro")
    print("total mass %.3f kg" % sum(v[0] for v in inertials.values()))


if __name__ == "__main__":
    main()
