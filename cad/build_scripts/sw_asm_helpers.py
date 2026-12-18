# CS-113 assembly helpers (run inside SOLIDWORKS after sw_helpers.py).
# Components are placed by mates only: no MathTransform arrays (that call froze SOLIDWORKS 2023).
ASM_PATH = os.path.join(CAD_DIR, "CS113_Arm_Assembly.SLDASM")
ALIGNED = int(swconst.swMateAlign_e.swMateAlignALIGNED)
ANTI = int(swconst.swMateAlign_e.swMateAlignANTI_ALIGNED)
CLOSEST = int(swconst.swMateAlign_e.swMateAlignCLOSEST)
COINCIDENT = int(swconst.swMateType_e.swMateCOINCIDENT)
CONCENTRIC = int(swconst.swMateType_e.swMateCONCENTRIC)
PARALLEL = int(swconst.swMateType_e.swMatePARALLEL)
DISTANCE = int(swconst.swMateType_e.swMateDISTANCE)
SYMMETRIC = int(swconst.swMateType_e.swMateSYMMETRIC)


def open_silent(path):
    doc = swApp.GetOpenDocumentByName(path)
    if doc is None:
        spec = swApp.GetOpenDocSpec(path)
        spec.Silent = True
        doc = swApp.OpenDoc7(spec)
    if doc is None:
        raise RuntimeError("could not open " + path)
    return sw.IModelDoc2(doc)


def faces_of(component):
    bodies_found, info = component.GetBodies3(SOLID, None)
    return [face for body in (bodies_found or []) for face in body.GetFaces()]


def comp_face(component, normal, point, tolerance=1e-5):
    """Planar face of a component, given in the component's own part coordinates (mm)."""
    target = [value * MM for value in point]
    for face in faces_of(component):
        surface = face.GetSurface()
        if not surface.IsPlane() or math.dist(list(face.Normal), normal) > 1e-6:
            continue
        root = list(surface.PlaneParams)[3:6]
        if abs(sum((target[i] - root[i]) * normal[i] for i in range(3))) > tolerance:
            continue
        box = list(face.GetBox())
        if all(box[i] - tolerance <= target[i] <= box[i + 3] + tolerance for i in range(3)):
            return face
    raise RuntimeError("face not found on %s normal %s point %s" % (component.Name2, normal, point))


def comp_cylinder(component, point, diameter, tolerance=1e-5):
    """Cylindrical face whose axis passes through `point` (part mm) with the given diameter (mm)."""
    p = [value * MM for value in point]
    for face in faces_of(component):
        surface = face.GetSurface()
        if not surface.IsCylinder():
            continue
        v = list(surface.CylinderParams)
        if abs(2.0 * v[6] - diameter * MM) > tolerance:
            continue
        off = [p[i] - v[i] for i in range(3)]
        along = sum(off[i] * v[3 + i] for i in range(3))
        if math.dist(off, [along * v[3 + i] for i in range(3)]) < tolerance:
            return face
    raise RuntimeError("cylinder not found on %s at %s d=%s" % (component.Name2, point, diameter))


def comp_plane(component, name):
    feature = component.FeatureByName(name)
    if feature is None:
        raise RuntimeError("plane %s not found on %s" % (name, component.Name2))
    return feature


def _pick(assembly, entity, append, mark):
    data = assembly.SelectionManager.CreateSelectData()
    data.Mark = mark
    try:
        return entity.Select4(append, data)
    except AttributeError:
        return entity.Select2(append, mark)


def mate(assembly, kind, first, second, align=CLOSEST, name=None, distance=0.0, upper=None, lower=None, flip=False):
    assembly.ClearSelection2(True)
    if not (_pick(assembly, first, False, 1) and _pick(assembly, second, True, 1)):
        raise RuntimeError("mate %s: entity not selected" % name)
    up = distance if upper is None else upper
    low = distance if lower is None else lower
    made, error = assembly.AddMate5(kind, align, flip, distance * MM, up * MM, low * MM, 0.0, 0.0,
                                    0.0, 0.0, 0.0, False, False, 0, 0)
    assembly.ClearSelection2(True)
    if made is None or int(error) != 1:
        raise RuntimeError("mate %s failed, error %s" % (name, int(error)))
    if name:
        feature = _mate_feature(assembly, made)
        if feature is not None:
            feature.Name = name
    return made


def _mate_feature(assembly, mate_object):
    group = [f for f in features(assembly, "MateGroup")]
    if not group:
        return None
    sub = group[0].GetFirstSubFeature()
    last = None
    while sub is not None:
        last = sub
        sub = sub.GetNextSubFeature()
    return last


def add_component(assembly, part_name, near_mm):
    path = os.path.join(CAD_DIR, part_name + ".SLDPRT")
    doc = open_silent(path)
    swApp.ActivateDoc3(assembly.GetTitle(), False, 0, 0)
    comp = assembly.AddComponent5(path, 0, "", False, "", near_mm[0] * MM, near_mm[1] * MM, near_mm[2] * MM)
    if comp is None:
        raise RuntimeError("AddComponent5 failed for " + part_name)
    if comp.IsFixed():
        comp.Select4(False, None, False)
        assembly.UnfixComponent()
        assembly.ClearSelection2(True)
    # close the part window again; the component stays loaded in the assembly
    swApp.CloseDoc(doc.GetTitle())
    swApp.ActivateDoc3(assembly.GetTitle(), False, 0, 0)
    return comp


def component(assembly, prefix):
    for comp in assembly.GetComponents(True) or []:
        if comp.Name2.startswith(prefix):
            return comp
    raise RuntimeError("component %s not found" % prefix)


def mate_report(assembly):
    found = []
    for group in features(assembly, "MateGroup"):
        sub = group.GetFirstSubFeature()
        while sub is not None:
            found.append([sub.Name, sub.GetTypeName2(), sub.GetErrorCode2(False)[0]])
            sub = sub.GetNextSubFeature()
    return found


def placements(assembly):
    found = []
    for comp in assembly.GetComponents(True) or []:
        data = list(comp.Transform2.ArrayData)
        found.append({"name": comp.Name2, "R": [round(v, 4) for v in data[:9]],
                      "t_mm": [round(v / MM, 3) for v in data[9:12]], "fixed": comp.IsFixed(),
                      "status": int(comp.GetConstrainedStatus())})
    return found


def save_assembly(assembly):
    assembly.EditRebuild3()
    saved, errors, warnings = assembly.Extension.SaveAs3(ASM_PATH, 0, SILENT, None, None, 0, 0)
    if not saved:
        raise RuntimeError("assembly save failed %s %s" % (errors, warnings))
    return ASM_PATH
