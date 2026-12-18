"""Sampled self-collision / floor sweep of the CS-113 URDF (no ROS needed).

Each link's visual meshes are voxelised (1 mm), eroded by one voxel so that touching faces
(shafts in bores, fingers on the rail) do not count, and the boundary voxels of one link are
looked up in the solid of every other link for each sampled joint configuration.
Run:  python _tools/collision_sweep.py      (numpy + scipy)
"""
import itertools
import json
import math
import struct
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2_ws" / "src" / "cs113_arm_description"
H = 0.001                       # voxel size (m)
JITTER = np.array([0.000137, 0.000291, 0.000173])


def read_stl(path):
    data = path.read_bytes()
    count = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + count * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(np.float64)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def floats(text):
    return [float(v) for v in text.split()]


# ------------------------------------------------------------------ model
urdf = ET.parse(PKG / "urdf" / "cs113_arm.urdf").getroot()
link_meshes = {}
for link in urdf.findall("link"):
    parts = []
    for visual in link.findall("visual"):
        origin = visual.find("origin")
        mesh = visual.find("geometry/mesh").get("filename").replace("package://cs113_arm_description/", "")
        # Display-only DAE files include non-solid skins. For the existing
        # solid sweep use the same closed, full-detail proxy as before.
        if mesh.endswith('.dae'):
            mesh = str(Path(mesh).with_suffix('.stl'))
        parts.append((PKG / mesh, rpy_matrix(*floats(origin.get("rpy"))), np.array(floats(origin.get("xyz")))))
    if parts:
        link_meshes[link.get("name")] = parts
joints = []
for joint in urdf.findall("joint"):
    origin = joint.find("origin")
    axis = joint.find("axis")
    joints.append({"name": joint.get("name"), "type": joint.get("type"), "parent": joint.find("parent").get("link"),
                   "child": joint.find("child").get("link"), "R0": rpy_matrix(*floats(origin.get("rpy"))),
                   "xyz": np.array(floats(origin.get("xyz"))), "axis": np.array(floats(axis.get("xyz"))) if axis is not None else None})
order, known = [], {"world"}
while len(order) < len(joints):
    for joint in joints:
        if joint not in order and joint["parent"] in known:
            order.append(joint)
            known.add(joint["child"])


def forward(q):
    poses = {"world": (np.eye(3), np.zeros(3))}
    for joint in order:
        R_p, t_p = poses[joint["parent"]]
        R = R_p @ joint["R0"]
        t = t_p + R_p @ joint["xyz"]
        value = q.get(joint["name"], 0.0)
        if joint["type"] == "revolute" and value:
            R = R @ axis_angle(joint["axis"], value)
        elif joint["type"] == "prismatic" and value:
            t = t + R @ (joint["axis"] * value)
        poses[joint["child"]] = (R, t)
    return poses


# ------------------------------------------------------------------ voxels
def voxelize_into(tris, lo, shape, occ):
    """Solid voxelisation of one closed mesh by z-ray parity, OR-ed into occ."""
    toggles = np.zeros(shape, dtype=np.int32)
    zc0 = lo[2] + 0.5 * H
    for tri in tris:
        a, b, c = tri
        xmin, ymin = np.minimum(np.minimum(a, b), c)[:2]
        xmax, ymax = np.maximum(np.maximum(a, b), c)[:2]
        i0 = max(int(math.ceil((xmin - lo[0]) / H - 0.5)), 0)
        i1 = min(int(math.floor((xmax - lo[0]) / H - 0.5)), shape[0] - 1)
        j0 = max(int(math.ceil((ymin - lo[1]) / H - 0.5)), 0)
        j1 = min(int(math.floor((ymax - lo[1]) / H - 0.5)), shape[1] - 1)
        if i1 < i0 or j1 < j0:
            continue
        ii, jj = np.meshgrid(np.arange(i0, i1 + 1), np.arange(j0, j1 + 1), indexing="ij")
        px = lo[0] + (ii + 0.5) * H
        py = lo[1] + (jj + 0.5) * H
        det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(det) < 1e-18:
            continue
        l1 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) / det
        l2 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) / det
        l3 = 1.0 - l1 - l2
        inside = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        if not inside.any():
            continue
        z = l1 * a[2] + l2 * b[2] + l3 * c[2]
        k = np.ceil((z[inside] - zc0) / H).astype(int)
        k = np.clip(k, 0, shape[2])
        keep = k < shape[2]
        np.add.at(toggles, (ii[inside][keep], jj[inside][keep], k[keep]), 1)
    occ |= (np.cumsum(toggles, axis=2) % 2).astype(bool)


class LinkSolid:
    def __init__(self, name, parts):
        meshes = []
        for path, R, t in parts:
            tris = read_stl(path) @ R.T + t + JITTER
            meshes.append(tris)
        allv = np.concatenate([m.reshape(-1, 3) for m in meshes])
        self.lo = allv.min(axis=0) - 2 * H
        hi = allv.max(axis=0) + 2 * H
        self.shape = tuple(int(v) for v in np.ceil((hi - self.lo) / H))
        occ = np.zeros(self.shape, dtype=bool)
        for tris in meshes:
            voxelize_into(tris, self.lo, self.shape, occ)
        self.solid = ndimage.binary_erosion(occ, iterations=1)
        boundary = self.solid & ~ndimage.binary_erosion(self.solid, iterations=1)
        idx = np.argwhere(boundary)
        self.points = self.lo + (idx + 0.5) * H - JITTER          # link frame, metres
        self.name = name
        self.volume_cm3 = occ.sum() * H ** 3 * 1e6
        p_lo, p_hi = self.points.min(axis=0), self.points.max(axis=0)
        self.corners = np.array([[x, y, z] for x in (p_lo[0], p_hi[0]) for y in (p_lo[1], p_hi[1]) for z in (p_lo[2], p_hi[2])])

    def contains(self, pts):
        idx = np.floor((pts + JITTER - self.lo) / H).astype(int)
        ok = np.all((idx >= 0) & (idx < np.array(self.shape)), axis=1)
        hits = np.zeros(len(pts), dtype=bool)
        sel = idx[ok]
        hits[ok] = self.solid[sel[:, 0], sel[:, 1], sel[:, 2]]
        return hits


def collisions(solids, q, pairs):
    poses = forward(q)
    boxes = {}
    for name, solid in solids.items():
        R, t = poses[name]
        corners = solid.corners @ R.T + t
        boxes[name] = (corners.min(axis=0), corners.max(axis=0))
    found = []
    for a, b in pairs:
        (alo, ahi), (blo, bhi) = boxes[a], boxes[b]
        if np.any(ahi < blo) or np.any(bhi < alo):
            continue
        if len(solids[a].points) > len(solids[b].points):
            a, b = b, a
            blo, bhi = boxes[b]
        Ra, ta = poses[a]
        Rb, tb = poses[b]
        world = solids[a].points @ Ra.T + ta
        near = np.all((world >= blo - H) & (world <= bhi + H), axis=1)
        if not near.any():
            continue
        world = world[near]
        local = (world - tb) @ Rb
        n = int(solids[b].contains(local).sum())
        if n:
            found.append((a, b, n))
    return found, poses


def min_floor_z(solids, poses, names):
    out = {}
    for name in names:
        R, t = poses[name]
        if (solids[name].corners @ R.T + t)[:, 2].min() > 0.0:
            out[name] = 1.0
            continue
        out[name] = float((solids[name].points @ R.T + t)[:, 2].min())
    return out


def main():
    start = time.time()
    solids = {name: LinkSolid(name, parts) for name, parts in link_meshes.items()}
    names = list(solids)
    print("voxelised %d links in %.1f s:" % (len(names), time.time() - start),
          {n: round(s.volume_cm3, 1) for n, s in solids.items()})
    pairs = [(a, b) for a, b in itertools.combinations(names, 2)]
    moving = [n for n in names if n != "base_link"]
    report = {"voxel_mm": H * 1000, "pairs": len(pairs), "checks": {}}

    # positive controls: configurations that must collide
    controls = {
        "wrist pitch 150 deg (cup into forearm)": {"wrist_pitch_joint": math.radians(150)},
        "elbow 170 deg (forearm folds into upper arm)": {"elbow_joint": math.radians(170)},
    }
    for label, q in controls.items():
        found, _ = collisions(solids, q, pairs)
        report["checks"]["control: " + label] = found
        print("control", label, "->", found[:3])

    # A) arm sweep: shoulder x elbow x wrist pitch (roll 0), fingers closed and open, waist 0 and 45 deg
    lim = {"shoulder_joint": (-30, 110, 10), "elbow_joint": (-10, 90, 10), "wrist_pitch_joint": (-90, 90, 15)}
    grid = {k: np.radians(np.arange(v[0], v[1] + 0.1, v[2])) for k, v in lim.items()}
    self_hits, floor_hits, count = [], [], 0
    for waist, fingers in itertools.product((0.0, math.radians(45)), (0.0, 0.025)):
        for qs, qe, qw in itertools.product(grid["shoulder_joint"], grid["elbow_joint"], grid["wrist_pitch_joint"]):
            q = {"waist_joint": waist, "shoulder_joint": qs, "elbow_joint": qe, "wrist_pitch_joint": qw,
                 "left_finger_joint": fingers, "right_finger_joint": fingers}
            found, poses = collisions(solids, q, pairs)
            count += 1
            pose = [round(math.degrees(v)) for v in (waist, qs, qe, qw)] + [fingers * 1000]
            if found:
                self_hits.append({"pose_deg_mm": pose, "pairs": found})
            low = min_floor_z(solids, poses, moving)
            below = {k: round(v * 1000, 1) for k, v in low.items() if v < -0.0005}
            if below:
                floor_hits.append({"pose_deg_mm": pose, "below_floor_mm": below})
    report["checks"]["A arm sweep poses"] = count
    report["checks"]["A self-collisions"] = self_hits
    report["checks"]["A floor penetrations"] = floor_hits[:40]
    report["checks"]["A floor penetration count"] = len(floor_hits)
    print("A) %d poses, %d self-collision poses, %d below-floor poses" % (count, len(self_hits), len(floor_hits)))

    # B) wrist sweep: pitch x roll x fingers with the arm straight up
    wrist_hits, count = [], 0
    for qw, qr, fingers in itertools.product(np.radians(np.arange(-90, 90.1, 10)), np.radians(np.arange(-180, 180, 30)), (0.0, 0.025)):
        q = {"wrist_pitch_joint": qw, "wrist_roll_joint": qr, "left_finger_joint": fingers, "right_finger_joint": fingers}
        found, _ = collisions(solids, q, pairs)
        count += 1
        if found:
            wrist_hits.append({"pitch_roll_deg": [round(math.degrees(qw)), round(math.degrees(qr))], "fingers_mm": fingers * 1000, "pairs": found})
    report["checks"]["B wrist sweep poses"] = count
    report["checks"]["B self-collisions"] = wrist_hits
    print("B) %d poses, %d self-collision poses" % (count, len(wrist_hits)))

    # C) first contact beyond the limits (single joint, others at zero)
    first = {}
    for joint, direction in (("wrist_pitch_joint", 1), ("wrist_pitch_joint", -1), ("elbow_joint", 1), ("elbow_joint", -1),
                             ("shoulder_joint", 1), ("shoulder_joint", -1)):
        hit = None
        for deg in range(0, 181, 1):
            found, _ = collisions(solids, {joint: math.radians(direction * deg)}, pairs)
            if found:
                hit = direction * deg
                break
        first["%s %s" % (joint, "+" if direction > 0 else "-")] = hit
    report["checks"]["C first self-contact (deg, others at 0)"] = first
    print("C) first contact:", first)
    report["elapsed_s"] = round(time.time() - start, 1)
    # classify: contacts with the robot's own base/turret happen only when the hand is folded down onto them
    # (a workspace limit like the floor, handled by the planner); contacts between the arm links themselves are design errors
    fixed_side = {"base_link", "turret_link"}
    arm_only = [h for h in self_hits if any(not ({a, b} & fixed_side) for a, b, n in h["pairs"])]
    base_or_turret = [h for h in self_hits if h not in arm_only]
    report["checks"]["A contacts between arm links (design errors)"] = arm_only
    report["checks"]["A hand folded onto own base/turret (planner must avoid)"] = len(base_or_turret)
    if base_or_turret:
        poses = np.array([h["pose_deg_mm"] for h in base_or_turret])
        report["checks"]["A base/turret contact envelope (min shoulder, min elbow deg)"] = [float(poses[:, 1].min()), float(poses[:, 2].min())]
    out = ROOT / "_tools" / "collision_sweep_report.json"
    out.write_text(json.dumps(report, indent=2))
    print("A) contacts between arm links: %d poses; hand on own base/turret: %d poses" % (len(arm_only), len(base_or_turret)))
    print("report:", out, "elapsed %.1f s" % (time.time() - start))
    ok = not arm_only and not wrist_hits and all(report["checks"]["control: " + k] for k in controls)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
