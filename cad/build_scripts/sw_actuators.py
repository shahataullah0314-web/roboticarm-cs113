# CS-113 robotic arm redesign - purchased actuators modelled from the manufacturers' catalogue drawings.
# Run inside SOLIDWORKS after sw_helpers.py. Sizes in millimetres.
#
# Frame of every actuator part (same as the placeholders they replace, so the assembly interfaces keep their meaning):
#   origin = output axis in the mounting face, +Y = output shaft direction,
#   Right plane (x = 0) and Front plane (z = 0) contain the output axis.
#
# Sources (checked 2026-12): StepperOnline product pages / PDF datasheets
#   17HS15-1684S-PG5  : NEMA17 L=40 mm, 0.36 N.m holding, 1.68 A, PG 5.18:1 (gearbox L 27.3 mm, eff. 90 %), 460 g
#   17HS19-1684S-PG19 : NEMA17 L=48 mm, 0.52 N.m holding, 1.68 A, PG 19.19:1 (gearbox L 35 mm, eff. 80 %), 560 g
#   both gearboxes    : max. permissible torque 3 N.m, momentary 5 N.m, backlash <= 3 deg,
#                       output shaft D8 x 20, pilot D22 x 2, 4 x M3 on PCD 28
#   17HS08-1004S      : NEMA17 pancake 42 x 42 x 20 mm, 0.16 N.m holding, 1.0 A, shaft D5 x 20, boss D22, 140 g
#   TowerPro MG996R   : case 40.7 x 19.7 x 37 mm, ears 54 mm span / 2.4 mm thick, holes 48 mm apart,
#                       25T spline D5.9, 9.4 kgf.cm @ 4.8 V / 11 kgf.cm @ 6 V, 0.17 / 0.14 s per 60 deg, 55 g
from System import Array, Double

ALL_CONFIGS = int(swconst.swInConfigurationOpts_e.swAllConfiguration)
STEP_DIR = os.path.join(CAD_DIR, "STEP")
STL_DIR = os.path.join(CAD_DIR, "_build", "stl_sw_mm")
SQRT2 = math.sqrt(2.0)

COLORS = {
    "gearbox": (0.80, 0.82, 0.85),
    "flange": (0.69, 0.72, 0.76),
    "end_cap": (0.88, 0.89, 0.91),
    "stack": (0.72, 0.76, 0.82),
    "shaft": (0.92, 0.92, 0.93),
    "connector": (0.98, 0.98, 0.94),
    "screw": (0.58, 0.61, 0.66),
    "servo_case": (0.93, 0.93, 0.95),
    "servo_cover": (0.86, 0.88, 0.92),
    "spline": (0.86, 0.78, 0.52),
    "lead": (0.86, 0.36, 0.30),
}

GEARMOTORS = {
    "CS113_Stepper_17HS15-1684S-PG5": {
        "motor": "17HS15-1684S", "motor_length": 40.0, "holding_torque_nm": 0.36, "rated_current_a": 1.68,
        "ratio": 5.18, "efficiency": 0.90, "gearbox_length": 27.3, "stages": 1,
        "max_permissible_torque_nm": 3.0, "momentary_torque_nm": 5.0, "mass_g": 460.0,
    },
    "CS113_Stepper_17HS19-1684S-PG19": {
        "motor": "17HS19-1684S", "motor_length": 48.0, "holding_torque_nm": 0.52, "rated_current_a": 1.68,
        "ratio": 19.19, "efficiency": 0.80, "gearbox_length": 35.0, "stages": 2,
        "max_permissible_torque_nm": 3.0, "momentary_torque_nm": 5.0, "mass_g": 560.0,
    },
}
PANCAKE = {"name": "CS113_Stepper_17HS08-1004S", "body_length": 20.0, "holding_torque_nm": 0.16,
           "rated_current_a": 1.0, "mass_g": 140.0}
SERVO = {"name": "CS113_Servo_MG996R", "mass_g": 55.0, "stall_torque_kgfcm_6v": 11.0, "stall_torque_kgfcm_4v8": 9.4,
         "speed_s_per_60deg_6v": 0.14, "speed_s_per_60deg_4v8": 0.17}


# ---------------------------------------------------------------- sketch helpers (model coordinates in, sketch out)
def model_point(part, x, y, z):
    sx, sy = to_sketch(part, x, y, z)
    return (round(sx, 6), round(sy, 6))


def _line_coord(line, axis):
    point = line.GetStartPoint2()
    return (point.X if axis == 0 else point.Y) / MM


def _place_line(part, candidates, axis, kind, name):
    """Locate the rectangle side nearest the origin: a dimension, or a relation when it passes through the origin."""
    best = min(candidates, key=lambda line: abs(_line_coord(line, axis)))
    value = _line_coord(best, axis)
    if abs(value) < 1e-6:
        relate(part, [best, "origin"], "sgCOINCIDENT")
        return
    at = (value / 2.0, -6.0) if kind == "h" else (-6.0, value / 2.0)
    dimension(part, [best, "origin"], kind, at, name, value=abs(value))


def rect(part, corners, names=(None, None, None, None)):
    """Rectangle through four model-space corners (mm) in the open sketch, fully dimensioned to the part origin.
    names: (length along sketch x, length along sketch y, x position, y position)."""
    pts = [model_point(part, *corner) for corner in corners]
    lines = polygon(part, pts)
    segments = list(zip(pts, pts[1:] + pts[:1]))
    horizontal = [line for line, (a, b) in zip(lines, segments) if abs(a[1] - b[1]) < 1e-6]
    vertical = [line for line, (a, b) in zip(lines, segments) if abs(a[0] - b[0]) < 1e-6]
    if len(horizontal) != 2 or len(vertical) != 2:
        raise RuntimeError("rectangle is not axis-aligned in the sketch: %s" % (pts,))
    xs = sorted({p[0] for p in pts})
    ys = sorted({p[1] for p in pts})
    dimension(part, [horizontal[0]], None, ((xs[0] + xs[1]) / 2.0, ys[1] + 5.0), names[0], value=xs[1] - xs[0])
    dimension(part, [vertical[0]], None, (xs[1] + 5.0, (ys[0] + ys[1]) / 2.0), names[1], value=ys[1] - ys[0])
    _place_line(part, vertical, 0, "h", names[2])
    _place_line(part, horizontal, 1, "v", names[3])
    return lines


def square_y(part, half, y, names=(None, None, None, None)):
    """Centred square of side 2*half on a sketch plane normal to Y at height y."""
    return rect(part, [(-half, y, -half), (half, y, -half), (half, y, half), (-half, y, half)], names)


def chamfered_square(part, half, size, y, names=(None, None, None)):
    """NEMA outline: centred square of side 2*half with 45-degree corner chamfers of leg `size`,
    on a sketch plane normal to Y at height y. Fully defined: side lengths, position, chamfer legs;
    the four chamfers are equal and square to each other by relations."""
    h, c = half, size
    corners = [(-h + c, y, -h), (h - c, y, -h), (h, y, -h + c), (h, y, h - c),
               (h - c, y, h), (-h + c, y, h), (-h, y, h - c), (-h, y, -h + c)]
    pts = [model_point(part, *corner) for corner in corners]
    lines = polygon(part, pts)
    segments = list(zip(pts, pts[1:] + pts[:1]))
    horizontal = [line for line, (a, b) in zip(lines, segments) if abs(a[1] - b[1]) < 1e-6]
    vertical = [line for line, (a, b) in zip(lines, segments) if abs(a[0] - b[0]) < 1e-6]
    diagonal = [line for line, (a, b) in zip(lines, segments) if abs(a[1] - b[1]) >= 1e-6 and abs(a[0] - b[0]) >= 1e-6]
    if len(horizontal) != 2 or len(vertical) != 2 or len(diagonal) != 4:
        raise RuntimeError("chamfered square is not axis-aligned in the sketch: %s" % (pts,))
    for other in diagonal[1:]:
        relate(part, [diagonal[0], other], "sgSAMELENGTH")
    for first, second in zip(diagonal, diagonal[1:]):
        relate(part, [first, second], "sgPERPENDICULAR")
    dimension(part, vertical, "h", (0.0, h + 6.0), names[0], value=2.0 * h)
    dimension(part, horizontal, "v", (h + 6.0, 0.0), names[1], value=2.0 * h)
    _place_line(part, vertical, 0, "h", None)
    _place_line(part, horizontal, 1, "v", None)
    ends = [diagonal[0].GetStartPoint2(), diagonal[0].GetEndPoint2()]
    dimension(part, ends, "h", (h + 3.0, h + 3.0), names[2], value=c)
    dimension(part, ends, "v", (h + 6.0, h + 6.0), None, value=c)
    return lines


def circle_at(part, x, y, z, diameter, name=None, position_names=(None, None)):
    return hole_circle(part, model_point(part, x, y, z), diameter, name, position_names)


def face(part, normal, point):
    found = face_at(part, normal, point)
    if found is None:
        raise RuntimeError("face with normal %s through %s not found" % (normal, point))
    return found


def sketch_on_face(part, normal, point):
    return open_sketch(part, face(part, normal, point))


# ---------------------------------------------------------------- edge helpers and edge features
def all_edges(part):
    return [edge for body in bodies(part) for edge in body.GetEdges()]


def vertical_edges(part, xs, zs, y_a, y_b, tolerance=1e-3):
    """Straight edges parallel to Y at the given (x, z) corners running from y_a to y_b (mm)."""
    low, high = min(y_a, y_b), max(y_a, y_b)
    found = []
    for edge in all_edges(part):
        start, end = edge.GetStartVertex(), edge.GetEndVertex()
        if start is None or end is None:
            continue
        p = [value / MM for value in start.GetPoint()]
        q = [value / MM for value in end.GetPoint()]
        if abs(p[0] - q[0]) > tolerance or abs(p[2] - q[2]) > tolerance:
            continue
        if not any(abs(p[0] - x) < tolerance for x in xs) or not any(abs(p[2] - z) < tolerance for z in zs):
            continue
        ys = sorted((p[1], q[1]))
        if abs(ys[0] - low) < tolerance and abs(ys[1] - high) < tolerance:
            found.append(edge)
    return found


def circle_edges(part, center, radius, tolerance=1e-3):
    found = []
    for edge in all_edges(part):
        curve = edge.GetCurve()
        if curve is None or not curve.IsCircle():
            continue
        params = list(curve.CircleParams)
        if math.dist([value / MM for value in params[0:3]], center) < tolerance and abs(params[6] / MM - radius) < tolerance:
            found.append(edge)
    return found


def _select_edges(part, edges, label):
    part.ClearSelection2(True)
    for index, edge in enumerate(edges):
        if not edge.Select4(index > 0, None):
            raise RuntimeError(label + ": edge not selected")


def chamfer(part, edges, size, name, count=None):
    if count is not None and len(edges) != count:
        raise RuntimeError("%s: expected %d edges, found %d" % (name, count, len(edges)))
    _select_edges(part, edges, name)
    made = part.FeatureManager.InsertFeatureChamfer(4, 1, size * MM, math.radians(45.0), 0.0, 0.0, 0.0, 0.0)
    return checked(part, made, name)


def fillet(part, edges, radius, name, count=None):
    if count is not None and len(edges) != count:
        raise RuntimeError("%s: expected %d edges, found %d" % (name, count, len(edges)))
    _select_edges(part, edges, name)
    made = part.FeatureManager.FeatureFillet3(195, radius * MM, 0.0, 0.0, 0, 0, 0, None, None, None, None, None, None, None)
    return checked(part, made, name)


def chamfer_square_corners(part, half, y_a, y_b, size, name):
    return chamfer(part, vertical_edges(part, (-half, half), (-half, half), y_a, y_b), size, name, count=4)


# ---------------------------------------------------------------- appearance, mass, files
def color_feature(feature, rgb, specular=0.45, shininess=0.45):
    values = [rgb[0], rgb[1], rgb[2], 1.0, 1.0, specular, shininess, 0.0, 0.0]
    feature.SetMaterialPropertyValues2(Array[Double](values), ALL_CONFIGS, None)


def _set_toggle(name, value, saved):
    enum = getattr(swconst.swUserPreferenceToggle_e, name, None)
    if enum is not None:
        saved.append(("toggle", int(enum), swApp.GetUserPreferenceToggle(int(enum))))
        swApp.SetUserPreferenceToggle(int(enum), value)


def _set_integer(name, value, saved):
    enum = getattr(swconst.swUserPreferenceIntegerValue_e, name, None)
    if enum is not None:
        saved.append(("integer", int(enum), swApp.GetUserPreferenceIntegerValue(int(enum))))
        swApp.SetUserPreferenceIntegerValue(int(enum), value)


def export_files(part, name, step=True, stl=True):
    """STEP into CAD_Redesign/STEP and STL (part frame, mm, binary) into _build/stl_sw_mm; preferences restored."""
    out = {}
    part.ClearSelection2(True)
    if step:
        path = os.path.join(STEP_DIR, name + ".step")
        ok = part.Extension.SaveAs3(path, 0, SILENT, None, None, 0, 0)[0]
        if not ok:
            raise RuntimeError("STEP export failed for " + name)
        out["step"] = [path, os.path.getsize(path)]
    if stl:
        saved = []
        try:
            _set_toggle("swSTLDontTranslateToPositive", True, saved)
            _set_toggle("swSTLBinaryFormat", True, saved)
            _set_integer("swExportStlUnits", int(swconst.swLengthUnit_e.swMM), saved)
            path = os.path.join(STL_DIR, name + ".STL")
            ok = part.Extension.SaveAs3(path, 0, SILENT, None, None, 0, 0)[0]
            if not ok:
                raise RuntimeError("STL export failed for " + name)
            out["stl"] = [path, os.path.getsize(path)]
        finally:
            for kind, enum, value in reversed(saved):
                if kind == "toggle":
                    swApp.SetUserPreferenceToggle(enum, value)
                else:
                    swApp.SetUserPreferenceIntegerValue(enum, value)
    return out


def finish_purchased_part(part, name, mass_g, base_rgb, feature_colors, spec):
    """Equivalent density for the catalogue mass, colours, checks, save, STEP/STL export and report."""
    part.EditRebuild3()
    volume = mass_properties(part)["volume_m3"]
    density = (mass_g / 1000.0) / volume
    set_density(part, density)
    set_color(part, base_rgb)
    for feature_name, rgb in feature_colors.items():
        feature = part.FeatureByName(feature_name)
        if feature is not None:
            color_feature(feature, rgb)
    part.EditRebuild3()
    path = save_part(part, name + ".SLDPRT")
    files = export_files(part, name)
    report = {
        "path": path,
        "catalogue": spec,
        "density": round(density, 1),
        "measure": measure(part),
        "mass": mass_properties(part),
        "cylinders": cylinder_faces(part),
        "files": files,
    }
    write_report(name, report)
    return report


# ---------------------------------------------------------------- NEMA17 building blocks
def nema_body(part, y_top, lengths, chamfers=(5.0, 3.0, 5.0), sides=(42.3, 42.0, 42.3), names=("FrontEndCap", "StatorStack", "RearEndCap")):
    """Front end cap, laminated stator stack and rear end cap, grown downwards (-Y) from the plane y_top."""
    y = y_top
    made = []
    for length, side, size, name in zip(lengths, sides, chamfers, names):
        half = side / 2.0
        sketch_on_face(part, [0.0, -1.0, 0.0], (0.0, y, 0.0))
        chamfered_square(part, half, size, y, (name + "Width", name + "Height", name + "Chamfer"))
        sketch = close_sketch(part, name + "Sketch")
        made.append(extrude(part, sketch, length, name=name))
        y -= length
    return y


def shaft_flat(part, shaft_d, y_from, y_to, depth=0.5, name="ShaftFlat"):
    """D-flat on the +Z side of the shaft: a rectangle on the Right plane cut through all in both directions."""
    right = base_planes(part)[2]
    open_sketch(part, right)
    r = shaft_d / 2.0
    flat = r - depth
    rect(part, [(0.0, y_from, flat), (0.0, y_from, r + 1.0), (0.0, y_to, r + 1.0), (0.0, y_to, flat)],
         (name + "Width", name + "Length", name + "Depth", name + "Start"))
    sketch = close_sketch(part, name + "Sketch")
    return cut(part, sketch, None, both=True, name=name)


def rear_screw_heads(part, y_rear, name="RearScrews"):
    """Four recessed through-bolt heads on the rear end cap (31 mm square pattern)."""
    sketch_on_face(part, [0.0, -1.0, 0.0], (0.0, y_rear, 0.0))
    for index, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        circle_at(part, 15.5 * sx, y_rear, 15.5 * sz, 5.5, name + "HeadDia%d" % index)
    sketch = close_sketch(part, name + "Sketch")
    cut(part, sketch, 0.8, name=name)
    sketch_on_face(part, [0.0, -1.0, 0.0], (0.0, y_rear, 0.0))
    for index, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        circle_at(part, 15.5 * sx, y_rear, 15.5 * sz, 2.5, name + "SocketDia%d" % index)
    sketch = close_sketch(part, name + "SocketSketch")
    return cut(part, sketch, 2.3, name=name + "Sockets")


def side_connector(part, y_mid, half_side=21.15, name="Connector", protrude=3.0):
    """JST-PH 6-pin connector housing on the -Z side of the rear end cap, with its receptacle opening."""
    z_face = -half_side
    sketch_on_face(part, [0.0, 0.0, -1.0], (0.0, y_mid, z_face))
    rect(part, [(-7.75, y_mid - 3.0, z_face), (7.75, y_mid - 3.0, z_face), (7.75, y_mid + 3.0, z_face), (-7.75, y_mid + 3.0, z_face)],
         (name + "Width", name + "Height", None, None))
    sketch = close_sketch(part, name + "Sketch")
    housing = extrude(part, sketch, protrude, name=name)
    z_out = z_face - protrude
    sketch_on_face(part, [0.0, 0.0, -1.0], (0.0, y_mid, z_out))
    rect(part, [(-6.5, y_mid - 1.7, z_out), (6.5, y_mid - 1.7, z_out), (6.5, y_mid + 1.7, z_out), (-6.5, y_mid + 1.7, z_out)],
         (name + "OpeningWidth", name + "OpeningHeight", None, None))
    sketch = close_sketch(part, name + "OpeningSketch")
    cut(part, sketch, 2.5, name=name + "Receptacle")
    return housing


# ---------------------------------------------------------------- StepperOnline NEMA17 + planetary gearbox
def build_gearmotor(name):
    spec = GEARMOTORS[name]
    part = new_part()
    front, top, right = base_planes(part)
    Lg, Lm, stages = spec["gearbox_length"], spec["motor_length"], spec["stages"]
    flange_t, cap_h = 6.0, 4.0
    housing_bottom = -(Lg - flange_t)

    # output bearing cap D34 x 4 (its face is the mounting face, y = 0)
    open_sketch(part, top)
    circle_at(part, 0.0, 0.0, 0.0, 34.0, "OutputCapDia")
    sketch = close_sketch(part, "OutputCapSketch")
    extrude(part, sketch, cap_h, reverse=True, name="OutputCap")

    # ring-gear housing D36, one band per planetary stage, shallow groove between stages
    groove = 1.0
    band = (Lg - flange_t - cap_h - groove * (stages - 1)) / stages
    y = -cap_h
    pieces = []
    for stage in range(stages):
        if stage > 0:
            pieces.append(("StageGroove%d" % stage, 35.0, groove))
        pieces.append(("GearStage%d" % (stage + 1), 36.0, band))
    for piece_name, diameter, length in pieces:
        sketch_on_face(part, [0.0, -1.0, 0.0], (0.0, y, 0.0))
        circle_at(part, 0.0, y, 0.0, diameter, piece_name + "Dia")
        sketch = close_sketch(part, piece_name + "Sketch")
        extrude(part, sketch, length, name=piece_name)
        y -= length

    # gearbox input flange (motor adapter plate), 42 x 42 x 6 with corner chamfers
    sketch_on_face(part, [0.0, -1.0, 0.0], (0.0, housing_bottom, 0.0))
    chamfered_square(part, 21.0, 4.0, housing_bottom, ("InputFlangeWidth", "InputFlangeHeight", "InputFlangeChamfer"))
    sketch = close_sketch(part, "InputFlangeSketch")
    extrude(part, sketch, flange_t, name="InputFlange")

    # NEMA17 motor: front cap 8, stator stack, rear cap 8
    y_rear = nema_body(part, -Lg, (8.0, Lm - 16.0, 8.0))

    # output: pilot D22 x 2, shaft D8 to 20 mm from the mounting face, tip chamfer, D-flat 15 long
    sketch_on_face(part, [0.0, 1.0, 0.0], (0.0, 0.0, 0.0))
    circle_at(part, 0.0, 0.0, 0.0, 22.0, "PilotDia")
    sketch = close_sketch(part, "PilotSketch")
    extrude(part, sketch, 2.0, name="Pilot")
    sketch_on_face(part, [0.0, 1.0, 0.0], (0.0, 2.0, 0.0))
    circle_at(part, 0.0, 2.0, 0.0, 8.0, "OutputShaftDia")
    sketch = close_sketch(part, "OutputShaftSketch")
    extrude(part, sketch, 18.0, name="OutputShaft")
    chamfer(part, circle_edges(part, (0.0, 20.0, 0.0), 4.0), 0.5, "ShaftTipChamfer", count=1)
    shaft_flat(part, 8.0, 5.0, 21.0, 0.5, "OutputShaftFlat")

    # 4 x M3 tapped holes (tap drill D2.5 x 6) on PCD 28 at 45 deg in the mounting face
    sketch_on_face(part, [0.0, 1.0, 0.0], (15.0, 0.0, 0.0))
    p = 14.0 / SQRT2
    for index, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        circle_at(part, p * sx, 0.0, p * sz, 2.5, "M3TapDia%d" % index)
    sketch = close_sketch(part, "MountingHolesSketch")
    cut(part, sketch, 6.0, name="MountingHoles")

    # four M3 socket-head screws joining the gearbox flange to the motor (31 mm square)
    sketch_on_face(part, [0.0, 1.0, 0.0], (15.5, housing_bottom, 15.5))
    for index, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        circle_at(part, 15.5 * sx, housing_bottom, 15.5 * sz, 5.5, "FlangeScrewHeadDia%d" % index)
    sketch = close_sketch(part, "FlangeScrewsSketch")
    extrude(part, sketch, 3.0, name="FlangeScrews")
    sketch_on_face(part, [0.0, 1.0, 0.0], (15.5, housing_bottom + 3.0, 15.5))
    for index, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        circle_at(part, 15.5 * sx, housing_bottom + 3.0, 15.5 * sz, 2.5, "FlangeScrewSocketDia%d" % index)
    sketch = close_sketch(part, "FlangeScrewSocketsSketch")
    cut(part, sketch, 2.0, name="FlangeScrewSockets")

    rear_screw_heads(part, y_rear)
    side_connector(part, y_rear + 4.0)

    feature_colors = {
        "OutputCap": COLORS["gearbox"], "InputFlange": COLORS["flange"],
        "FrontEndCap": COLORS["end_cap"], "StatorStack": COLORS["stack"], "RearEndCap": COLORS["end_cap"],
        "Pilot": COLORS["shaft"], "OutputShaft": COLORS["shaft"], "ShaftTipChamfer": COLORS["shaft"], "OutputShaftFlat": COLORS["shaft"],
        "FlangeScrews": COLORS["screw"], "FlangeScrewSockets": COLORS["screw"],
        "RearScrews": COLORS["screw"], "RearScrewsSockets": COLORS["screw"],
        "Connector": COLORS["connector"], "ConnectorReceptacle": COLORS["connector"],
    }
    for piece_name, diameter, length in pieces:
        feature_colors[piece_name] = COLORS["gearbox"]
    return part, finish_purchased_part(part, name, spec["mass_g"], COLORS["gearbox"], feature_colors, spec)


# ---------------------------------------------------------------- StepperOnline 17HS08-1004S pancake stepper
def build_pancake():
    spec = PANCAKE
    name = spec["name"]
    part = new_part()
    front, top, right = base_planes(part)
    # front end cap from the Top plane downwards
    open_sketch(part, top)
    chamfered_square(part, 21.15, 5.0, 0.0, ("FrontEndCapWidth", "FrontEndCapHeight", "FrontEndCapChamfer"))
    sketch = close_sketch(part, "FrontEndCapSketch")
    extrude(part, sketch, 6.0, reverse=True, name="FrontEndCap")
    y_rear = nema_body(part, -6.0, (8.0, 6.0), chamfers=(3.0, 5.0), sides=(42.0, 42.3), names=("StatorStack", "RearEndCap"))

    # pilot boss D22 x 2 and shaft D5 to 20 mm from the mounting face (D-flat 15 long)
    sketch_on_face(part, [0.0, 1.0, 0.0], (0.0, 0.0, 0.0))
    circle_at(part, 0.0, 0.0, 0.0, 22.0, "PilotDia")
    sketch = close_sketch(part, "PilotSketch")
    extrude(part, sketch, 2.0, name="Pilot")
    sketch_on_face(part, [0.0, 1.0, 0.0], (0.0, 2.0, 0.0))
    circle_at(part, 0.0, 2.0, 0.0, 5.0, "ShaftDia")
    sketch = close_sketch(part, "ShaftSketch")
    extrude(part, sketch, 18.0, name="Shaft")
    chamfer(part, circle_edges(part, (0.0, 20.0, 0.0), 2.5), 0.3, "ShaftTipChamfer", count=1)
    shaft_flat(part, 5.0, 5.0, 21.0, 0.5, "ShaftFlat")

    # 4 x M3 x 4.5 deep on the 31 mm square in the front face
    sketch_on_face(part, [0.0, 1.0, 0.0], (15.0, 0.0, 0.0))
    for index, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        circle_at(part, 15.5 * sx, 0.0, 15.5 * sz, 2.5, "M3TapDia%d" % index)
    sketch = close_sketch(part, "MountingHolesSketch")
    cut(part, sketch, 4.5, name="MountingHoles")

    rear_screw_heads(part, y_rear)
    # flush connector receptacle on the -X side of the rear end cap (no protrusion: the motor sits in the wrist cup)
    x_face = -21.15
    sketch_on_face(part, [-1.0, 0.0, 0.0], (x_face, y_rear + 3.0, 0.0))
    rect(part, [(x_face, y_rear + 1.0, -7.0), (x_face, y_rear + 1.0, 7.0), (x_face, y_rear + 5.2, 7.0), (x_face, y_rear + 5.2, -7.0)],
         ("ConnectorWidth", "ConnectorHeight", None, None))
    sketch = close_sketch(part, "ConnectorSketch")
    cut(part, sketch, 5.0, name="ConnectorReceptacle")

    feature_colors = {
        "FrontEndCap": COLORS["end_cap"], "StatorStack": COLORS["stack"], "RearEndCap": COLORS["end_cap"],
        "Pilot": COLORS["end_cap"], "Shaft": COLORS["shaft"], "ShaftTipChamfer": COLORS["shaft"], "ShaftFlat": COLORS["shaft"],
        "RearScrews": COLORS["screw"], "RearScrewsSockets": COLORS["screw"], "ConnectorReceptacle": COLORS["connector"],
    }
    return part, finish_purchased_part(part, name, spec["mass_g"], COLORS["end_cap"], feature_colors, spec)


# ---------------------------------------------------------------- TowerPro MG996R standard servo
def build_mg996r():
    spec = SERVO
    name = spec["name"]
    part = new_part()
    front, top, right = base_planes(part)
    x0, x1 = -10.15, 30.55          # case ends: output axis 10.15 mm from the end, case 40.7 long
    zc = 19.7 / 2.0                  # case half width
    inset = 0.2                      # top case and bottom cover are a little smaller than the middle case
    top_case_h, ear_t = 7.8, 2.4     # ears: 2.4 thick, underside 26.8 above the bottom of the 37 mm case
    middle_bottom, case_bottom = -32.4, -37.0
    ear_x0, ear_x1 = 10.2 - 27.0, 10.2 + 27.0
    ear_z = 9.35

    def case_rect(y, grow):
        return [(x0 - grow, y, -zc - grow), (x1 + grow, y, -zc - grow), (x1 + grow, y, zc + grow), (x0 - grow, y, zc + grow)]

    # top case (gear housing) from the mounting face y = 0 downwards
    open_sketch(part, top)
    rect(part, case_rect(0.0, -inset), ("TopCaseLength", "TopCaseWidth", "TopCaseEnd", "TopCaseSide"))
    sketch = close_sketch(part, "TopCaseSketch")
    extrude(part, sketch, top_case_h, reverse=True, name="TopCase")
    # middle case (motor, electronics) and bottom cover
    sketch_on_face(part, [0.0, -1.0, 0.0], (10.2, -top_case_h, 0.0))
    rect(part, case_rect(-top_case_h, 0.0), ("CaseLength", "CaseWidth", "CaseEnd", "CaseSide"))
    sketch = close_sketch(part, "MiddleCaseSketch")
    extrude(part, sketch, -top_case_h - middle_bottom, name="MiddleCase")
    sketch_on_face(part, [0.0, -1.0, 0.0], (10.2, middle_bottom, 0.0))
    rect(part, case_rect(middle_bottom, -inset), ("CoverLength", "CoverWidth", "CoverEnd", "CoverSide"))
    sketch = close_sketch(part, "BottomCoverSketch")
    extrude(part, sketch, middle_bottom - case_bottom, name="BottomCover")

    # mounting ears 54 mm span, top face flush with the top of the middle case
    sketch_on_face(part, [0.0, 1.0, 0.0], (x1 - 0.1, -top_case_h, 0.0))
    rect(part, [(ear_x0, -top_case_h, -ear_z), (ear_x1, -top_case_h, -ear_z), (ear_x1, -top_case_h, ear_z), (ear_x0, -top_case_h, ear_z)],
         ("EarSpan", "EarWidth", "EarEnd", "EarSide"))
    sketch = close_sketch(part, "MountingEarsSketch")
    extrude(part, sketch, ear_t, reverse=True, name="MountingEars")
    sketch_on_face(part, [0.0, 1.0, 0.0], (ear_x1 - 1.0, -top_case_h, 0.0))
    for index, x in enumerate((10.2 - 24.0, 10.2 + 24.0)):
        circle_at(part, x, -top_case_h, 0.0, 4.4, "EarHoleDia%d" % index)
    sketch = close_sketch(part, "EarHolesSketch")
    cut(part, sketch, None, name="EarHoles")

    # output: gear boss D13 x 2.2, 25T spline D5.9 x 3.8, M3 horn screw hole
    sketch_on_face(part, [0.0, 1.0, 0.0], (20.0, 0.0, 0.0))
    circle_at(part, 0.0, 0.0, 0.0, 13.0, "OutputBossDia")
    sketch = close_sketch(part, "OutputBossSketch")
    extrude(part, sketch, 2.2, name="OutputBoss")
    sketch_on_face(part, [0.0, 1.0, 0.0], (0.0, 2.2, 0.0))
    circle_at(part, 0.0, 2.2, 0.0, 5.9, "SplineDia")
    sketch = close_sketch(part, "SplineSketch")
    extrude(part, sketch, 3.8, name="Spline")
    chamfer(part, circle_edges(part, (0.0, 6.0, 0.0), 2.95), 0.3, "SplineChamfer", count=1)
    sketch_on_face(part, [0.0, 1.0, 0.0], (0.0, 6.0, 0.0))
    circle_at(part, 0.0, 6.0, 0.0, 2.5, "HornScrewDia")
    sketch = close_sketch(part, "HornScrewSketch")
    cut(part, sketch, 4.0, name="HornScrewHole")

    # four case screws in the bottom cover
    sketch_on_face(part, [0.0, -1.0, 0.0], (10.2, case_bottom, 0.0))
    for index, (x, z) in enumerate(((x0 + 3.2, zc - 3.0), (x1 - 3.2, zc - 3.0), (x1 - 3.2, -zc + 3.0), (x0 + 3.2, -zc + 3.0))):
        circle_at(part, x, case_bottom, z, 2.2, "CaseScrewDia%d" % index)
    sketch = close_sketch(part, "CaseScrewsSketch")
    cut(part, sketch, 1.5, name="CaseScrews")

    # cable grommet and the 3-wire lead stub at the far end of the case
    sketch_on_face(part, [1.0, 0.0, 0.0], (x1, -28.8, 0.0))
    rect(part, [(x1, -31.0, -3.0), (x1, -31.0, 3.0), (x1, -26.6, 3.0), (x1, -26.6, -3.0)],
         ("GrommetWidth", "GrommetHeight", "GrommetSide", "GrommetBottom"))
    sketch = close_sketch(part, "CableGrommetSketch")
    extrude(part, sketch, 2.5, name="CableGrommet")
    sketch_on_face(part, [1.0, 0.0, 0.0], (x1 + 2.5, -28.8, 0.0))
    rect(part, [(x1 + 2.5, -29.4, -1.9), (x1 + 2.5, -29.4, 1.9), (x1 + 2.5, -28.2, 1.9), (x1 + 2.5, -28.2, -1.9)],
         ("LeadWidth", "LeadThickness", "LeadSide", "LeadBottom"))
    sketch = close_sketch(part, "ServoLeadSketch")
    extrude(part, sketch, 6.0, name="ServoLead")

    # (no fillet on the case corners: FeatureFillet3 on these 12 edges crashed SOLIDWORKS 2023 SP0.1)
    feature_colors = {
        "TopCase": COLORS["servo_cover"], "BottomCover": COLORS["servo_cover"],
        "OutputBoss": COLORS["servo_cover"], "Spline": COLORS["spline"], "SplineChamfer": COLORS["spline"],
        "HornScrewHole": COLORS["spline"], "CaseScrews": COLORS["screw"],
        "CableGrommet": COLORS["servo_cover"], "ServoLead": COLORS["lead"],
    }
    return part, finish_purchased_part(part, name, spec["mass_g"], COLORS["servo_case"], feature_colors, spec)
