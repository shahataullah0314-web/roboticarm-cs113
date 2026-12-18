# CS-113 robotic arm redesign - shared helpers for SOLIDWORKS part scripts.
# Executed inside SOLIDWORKS (Python.NET); swApp, sw and swconst come from the host.
# All sizes passed to these helpers are millimetres unless a name ends in _m.
import glob
import json
import math
import os

MM = 0.001
SOLID = int(swconst.swBodyType_e.swSolidBody)
BLIND = int(swconst.swEndConditions_e.swEndCondBlind)
THROUGH = int(swconst.swEndConditions_e.swEndCondThroughAll)
MIDPLANE = int(swconst.swEndConditions_e.swEndCondMidPlane)
START = int(swconst.swStartConditions_e.swStartSketchPlane)
SILENT = int(swconst.swSaveAsOptions_e.swSaveAsOptions_Silent)
CAD_DIR = r"C:\Users\Ataulah Shah\Downloads\vieopro\Untitled project\CAD_Redesign"


def template(kind):
    prefs = swconst.swUserPreferenceStringValue_e
    files = [swApp.GetUserPreferenceStringValue(int(getattr(prefs, "swDefaultTemplate" + kind)))]
    folders = str(swApp.GetUserPreferenceStringValue(int(prefs.swFileLocationsDocumentTemplates)) or "")
    extension = {"Part": "prt", "Assembly": "asm", "Drawing": "drw"}[kind]
    for folder in folders.split(";"):
        if folder:
            files += sorted(glob.glob(os.path.join(folder, "*." + extension + "dot")))
    return [path for path in files if path and os.path.isfile(path)][0]


def features(doc, type_name=None):
    found = []
    feature = doc.FirstFeature()
    while feature is not None:
        if type_name is None or feature.GetTypeName2() == type_name:
            found.append(feature)
        feature = feature.GetNextFeature()
    return found


def new_part():
    part = swApp.NewDocument(template("Part"), 0, 0.0, 0.0)
    if part is None:
        raise RuntimeError("new part could not be created")
    part.Extension.SetUserPreferenceInteger(
        int(swconst.swUserPreferenceIntegerValue_e.swUnitSystem), 0,
        int(swconst.swUnitSystem_e.swUnitSystem_MMGS))
    return part


def base_planes(part):
    """Front (XY), Top (XZ), Right (YZ) in tree order."""
    return features(part, "RefPlane")[:3]


class Batch:
    """Create sketch geometry exactly as given (no snapping, no automatic relations)."""

    def __init__(self, part):
        self.sketch_manager = part.SketchManager

    def __enter__(self):
        self.add_to_db = self.sketch_manager.AddToDB
        self.display = self.sketch_manager.DisplayWhenAdded
        self.sketch_manager.AddToDB = True
        self.sketch_manager.DisplayWhenAdded = False
        return self.sketch_manager

    def __exit__(self, *exc):
        self.sketch_manager.DisplayWhenAdded = self.display
        self.sketch_manager.AddToDB = self.add_to_db
        return False


def open_sketch(part, entity, name=None):
    if part.SketchManager.ActiveSketch is not None:
        part.SketchManager.InsertSketch(True)
    part.ClearSelection2(True)
    if not entity.Select2(False, 0):
        raise RuntimeError("sketch plane or face was not selected")
    part.SketchManager.InsertSketch(True)
    if part.SketchManager.ActiveSketch is None:
        raise RuntimeError("sketch did not open")
    return part.SketchManager.ActiveSketch


def sketch_status(part):
    return int(part.SketchManager.ActiveSketch.GetConstrainedStatus())


def close_sketch(part, name=None, require_full=True):
    status = sketch_status(part)
    part.SketchManager.InsertSketch(True)
    sketch = features(part, "ProfileFeature")[-1]
    if name:
        sketch.Name = name
    if require_full and status != 3:
        raise RuntimeError("sketch %s is not fully defined (status %d)" % (sketch.Name, status))
    return sketch


def to_sketch(part, x, y, z):
    """Model point (mm) -> coordinates of the open sketch (mm)."""
    transform = part.SketchManager.ActiveSketch.ModelToSketchTransform
    point = swApp.GetMathUtility().CreatePoint([x * MM, y * MM, z * MM]).MultiplyTransform(transform)
    data = list(point.ArrayData)
    return data[0] / MM, data[1] / MM


def _select(part, pick, append, mark=0):
    if isinstance(pick, str) and pick == "origin":
        # by name: a pick at (0,0,0) can grab an on-screen manipulator instead of the origin
        if part.Extension.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0.0, 0.0, 0.0, append, mark, None, 0):
            return True
        return part.Extension.SelectByID2("", "EXTSKETCHPOINT", 0.0, 0.0, 0.0, append, mark, None, 0)
    if mark:
        data = part.SelectionManager.CreateSelectData()
        data.Mark = mark
        return pick.Select4(append, data)
    return pick.Select4(append, None)


def relate(part, picks, relation):
    part.ClearSelection2(True)
    for index, pick in enumerate(picks):
        if not _select(part, pick, index > 0):
            raise RuntimeError("relation %s: pick %d was not selected" % (relation, index))
    part.SketchAddConstraints(relation)
    part.ClearSelection2(True)


def merge(part, point_a, point_b):
    relate(part, [point_a, point_b], "sgMERGEPOINTS")


def dimension(part, picks, kind=None, at=(0.0, 0.0), name=None, value=None):
    """kind None: length/diameter/distance, 'h' horizontal, 'v' vertical. at: text position (mm).
    value (mm): drive the new dimension to this value so solver drift cannot change the design."""
    part.ClearSelection2(True)
    for index, pick in enumerate(picks):
        if not _select(part, pick, index > 0):
            raise RuntimeError("dimension: pick %d was not selected" % index)
    if kind == "h":
        made = part.AddHorizontalDimension2(at[0] * MM, at[1] * MM, 0.0)
    elif kind == "v":
        made = part.AddVerticalDimension2(at[0] * MM, at[1] * MM, 0.0)
    else:
        made = part.AddDimension2(at[0] * MM, at[1] * MM, 0.0)
    part.ClearSelection2(True)
    if made is None:
        raise RuntimeError("dimension %s was not created" % (name or ""))
    if name:
        made.GetDimension2(0).Name = name
    if value is not None:
        made.GetDimension2(0).SystemValue = abs(value) * MM
    return made


def polygon(part, points):
    """Closed polygon from sketch points (mm), endpoints merged, axis-aligned lines related H/V."""
    sketch_manager = part.SketchManager
    lines = []
    count = len(points)
    with Batch(part):
        for index in range(count):
            a = points[index]
            b = points[(index + 1) % count]
            line = sketch_manager.CreateLine(a[0] * MM, a[1] * MM, 0.0, b[0] * MM, b[1] * MM, 0.0)
            if line is None:
                raise RuntimeError("polygon line %d was not created" % index)
            lines.append(line)
    for index in range(count):
        merge(part, lines[index].GetEndPoint2(), lines[(index + 1) % count].GetStartPoint2())
    for index in range(count):
        a = points[index]
        b = points[(index + 1) % count]
        if abs(a[1] - b[1]) < 1e-9:
            relate(part, [lines[index]], "sgHORIZONTAL2D")
        elif abs(a[0] - b[0]) < 1e-9:
            relate(part, [lines[index]], "sgVERTICAL2D")
    return lines


def circle(part, center, diameter):
    with Batch(part) as sketch_manager:
        made = sketch_manager.CreateCircleByRadius(center[0] * MM, center[1] * MM, 0.0, diameter * MM / 2.0)
    if made is None:
        raise RuntimeError("circle was not created")
    return made


def locate_point(part, point, x, y, at=(0.0, 0.0), names=(None, None)):
    """Fix a sketch point at (x, y) mm from the origin with relations or dimensions."""
    if abs(x) < 1e-9 and abs(y) < 1e-9:
        relate(part, [point, "origin"], "sgCOINCIDENT")
        return
    if abs(x) < 1e-9:
        relate(part, [point, "origin"], "sgVERTICALPOINTS2D")
    else:
        dimension(part, [point, "origin"], "h", (x / 2.0 + at[0], y + 8.0 + at[1]), names[0], value=x)
    if abs(y) < 1e-9:
        relate(part, [point, "origin"], "sgHORIZONTALPOINTS2D")
    else:
        dimension(part, [point, "origin"], "v", (x + 8.0 + at[0], y / 2.0 + at[1]), names[1], value=y)


def hole_circle(part, center, diameter, name=None, position_names=(None, None)):
    made = circle(part, center, diameter)
    dimension(part, [made], None, (center[0] + diameter, center[1] + diameter), name, value=diameter)
    locate_point(part, made.GetCenterPoint2(), center[0], center[1], names=position_names)
    return made


def stadium(part, length, radius, length_name=None, radius_name=None):
    """Slot outline: arc centres at (0, 0) and (0, length) in sketch mm, radius `radius`."""
    sketch_manager = part.SketchManager
    L = length * MM
    R = radius * MM
    with Batch(part):
        bottom = sketch_manager.CreateArc(0.0, 0.0, 0.0, R, 0.0, 0.0, -R, 0.0, 0.0, -1)
        right = sketch_manager.CreateLine(R, 0.0, 0.0, R, L, 0.0)
        top = sketch_manager.CreateArc(0.0, L, 0.0, R, L, 0.0, -R, L, 0.0, 1)
        left = sketch_manager.CreateLine(-R, L, 0.0, -R, 0.0, 0.0)
    if None in (bottom, right, top, left):
        raise RuntimeError("stadium entities were not created")
    merge(part, bottom.GetStartPoint2(), right.GetStartPoint2())
    merge(part, right.GetEndPoint2(), top.GetStartPoint2())
    merge(part, top.GetEndPoint2(), left.GetStartPoint2())
    merge(part, left.GetEndPoint2(), bottom.GetEndPoint2())
    for arc, line in ((bottom, right), (top, right), (top, left), (bottom, left)):
        relate(part, [arc, line], "sgTANGENT")
    relate(part, [right], "sgVERTICAL2D")
    relate(part, [bottom, top], "sgSAMELENGTH")
    relate(part, [bottom.GetCenterPoint2(), "origin"], "sgCOINCIDENT")
    dimension(part, [bottom], None, (radius * 1.5, -radius * 1.5), radius_name, value=radius)
    dimension(part, [bottom.GetCenterPoint2(), top.GetCenterPoint2()], "v", (-radius * 2.0, length / 2.0), length_name, value=length)
    return bottom, right, top, left


def sketch_points(part):
    """All points of the open sketch in sketch mm, for checking drawn geometry."""
    found = []
    for point in part.SketchManager.ActiveSketch.GetSketchPoints2() or []:
        found.append((round(point.X / MM, 3), round(point.Y / MM, 3)))
    return found


def checked(part, feature, name=None):
    if feature is None:
        raise RuntimeError("%s was not created" % (name or "feature"))
    code, is_warning = feature.GetErrorCode2(False)
    if code and not is_warning:
        raise RuntimeError("%s reports error %d" % (name or feature.Name, code))
    if name:
        feature.Name = name
    part.ClearSelection2(True)
    return feature


def extrude(part, sketch, depth, end=None, reverse=False, merge_result=True, name=None):
    end = BLIND if end is None else end
    part.ClearSelection2(True)
    sketch.Select2(False, 0)
    made = part.FeatureManager.FeatureExtrusion3(
        True, False, reverse, end, BLIND, depth * MM, depth * MM, False, False, False, False, 0.0, 0.0,
        False, False, False, False, merge_result, True, True, START, 0.0, False)
    return checked(part, made, name)


def cut(part, sketch, depth=None, end=None, direction=None, both=False, name=None):
    """depth None: through all. direction True: along sketch normal, False: against, None: try both."""
    if end is None:
        end = THROUGH if depth is None else BLIND
    distance = (depth or 0.0) * MM
    if both:
        options = (True,)
    elif direction is None:
        options = (True, False)
    else:
        options = (direction,)
    for along in options:
        part.ClearSelection2(True)
        sketch.Select2(False, 0)
        made = part.FeatureManager.FeatureCut4(
            not both, False, along, end, end, distance, distance, False, False, False, False, 0.0, 0.0,
            False, False, False, False, False, True, True, True, True, False, START, 0.0, False, False)
        if made is not None:
            return checked(part, made, name)
    raise RuntimeError("cut %s removed nothing or failed" % (name or ""))


def revolve(part, sketch, angle_deg=360.0, name=None):
    part.ClearSelection2(True)
    sketch.Select2(False, 0)
    made = part.FeatureManager.FeatureRevolve2(
        True, True, False, False, False, False, BLIND, BLIND, math.radians(angle_deg), 0.0,
        False, False, 0.0, 0.0, 0, 0.0, 0.0, True, True, True)
    return checked(part, made, name)


def bodies(part):
    return list(part.GetBodies2(SOLID, False) or [])


def face_at(part, normal, point, tolerance=1e-5):
    """Planar face with outward `normal` whose plane and box contain `point` (mm)."""
    target = [value * MM for value in point]
    for body in bodies(part):
        for face in body.GetFaces():
            surface = face.GetSurface()
            if not surface.IsPlane():
                continue
            if math.dist(list(face.Normal), normal) > 1e-6:
                continue
            root = list(surface.PlaneParams)[3:6]
            if abs(sum((target[i] - root[i]) * normal[i] for i in range(3))) > tolerance:
                continue
            box = list(face.GetBox())
            if all(box[i] - tolerance <= target[i] <= box[i + 3] + tolerance for i in range(3)):
                return face
    return None


def cylinder_faces(part):
    found = []
    for body in bodies(part):
        for face in body.GetFaces():
            surface = face.GetSurface()
            if surface.IsCylinder():
                values = list(surface.CylinderParams)
                found.append({
                    "axis_point_mm": [round(v / MM, 3) for v in values[0:3]],
                    "axis_dir": [round(v, 4) for v in values[3:6]],
                    "diameter_mm": round(2.0 * values[6] / MM, 3),
                })
    unique = []
    for item in found:
        if item not in unique:
            unique.append(item)
    return unique


def set_material(part, name, database="SOLIDWORKS Materials"):
    config = part.ConfigurationManager.ActiveConfiguration.Name
    part.SetMaterialPropertyName2(config, database, name)
    applied = part.GetMaterialPropertyName2(config, "")
    return applied


def set_density(part, kg_per_m3):
    """Density used when no library material is assigned (purchased-part envelopes)."""
    part.Extension.SetUserPreferenceDouble(
        int(swconst.swUserPreferenceDoubleValue_e.swMaterialPropertyDensity), 0, float(kg_per_m3))


def set_color(part, rgb, specular=0.35, shininess=0.4):
    """Part colour plus body colour (body colour wins over the library material appearance)."""
    from System import Array, Double
    values = [rgb[0], rgb[1], rgb[2], 1.0, 1.0, specular, shininess, 0.0, 0.0]
    part.Extension.SetMaterialPropertyValues(values, int(swconst.swInConfigurationOpts_e.swAllConfiguration), None)
    for body in bodies(part):
        body.MaterialPropertyValues2 = Array[Double](values)


def mass_properties(part):
    properties = part.Extension.CreateMassProperty()
    properties.UseSystemUnits = True
    about_com = int(swconst.swMassPropertyMoment_e.swMassPropertyMomentAboutCenterOfMass)
    return {
        "mass_kg": properties.Mass,
        "volume_m3": properties.Volume,
        "density_kg_m3": properties.Density,
        "com_m": list(properties.CenterOfMass),
        "inertia_com_kgm2": list(properties.GetMomentOfInertia(about_com)),
    }


def measure(part):
    found_bodies = bodies(part)
    box = list(part.GetPartBox(True))
    errors = [[f.Name, f.GetErrorCode2(False)[0]] for f in features(part) if f.GetErrorCode2(False)[0]]
    props = mass_properties(part)
    return {
        "bodies": len(found_bodies),
        "volume_cm3": round(props["volume_m3"] * 1e6, 3),
        "mass_g": round(props["mass_kg"] * 1000.0, 2),
        "box_mm": [round(v / MM, 3) for v in box],
        "errors": errors,
    }


def save_part(part, file_name):
    path = os.path.join(CAD_DIR, file_name)
    part.ClearSelection2(True)
    part.EditRebuild3()
    saved, errors, warnings = part.Extension.SaveAs3(path, 0, SILENT, None, None, 0, 0)
    if not saved:
        raise RuntimeError("save failed: errors %s warnings %s" % (errors, warnings))
    return path


def write_report(name, data):
    folder = os.path.join(CAD_DIR, "_build", "reports")
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, name + ".json"), "w") as handle:
        json.dump(data, handle, indent=2)
