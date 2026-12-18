
import os, time, ctypes
from ctypes import wintypes

def matrix_of(transform):
    return list(transform.ArrayData)

def apply_row(data, point):
    x, y, z = point
    s = data[12]
    return (
        (x * data[0] + y * data[3] + z * data[6]) * s + data[9],
        (x * data[1] + y * data[4] + z * data[7]) * s + data[10],
    )

def client_size(view):
    handle = int(view.GetViewHWndx64())
    rect = wintypes.RECT()
    if not ctypes.windll.user32.GetClientRect(wintypes.HWND(handle), ctypes.byref(rect)):
        raise RuntimeError("Could not read the graphics view size")
    return float(rect.right - rect.left), float(rect.bottom - rect.top)

def frame_view(view, points, fill, out_aspect, mu):
    width, height = client_size(view)
    eff_w = min(width, height * out_aspect)
    eff_h = min(height, width / out_aspect)
    data = matrix_of(view.Transform)
    projected = [apply_row(data, p) for p in points]
    us = [q[0] for q in projected]
    vs = [q[1] for q in projected]
    picks = [us.index(min(us)), us.index(max(us)), vs.index(min(vs)), vs.index(max(vs))]
    extremes = [points[i] for i in picks]
    factor = min(fill * eff_w / max(max(us) - min(us), 1e-9), fill * eff_h / max(max(vs) - min(vs), 1e-9))
    view.Scale2 = view.Scale2 * factor

    def extents():
        d = matrix_of(view.Transform)
        q = [apply_row(d, p) for p in extremes]
        return q[0][0], q[1][0], q[2][1], q[3][1]

    for attempt in range(3):
        u0, u1, v0, v1 = extents()
        du = width / 2.0 - (u0 + u1) / 2.0
        dv = height / 2.0 - (v0 + v1) / 2.0
        if abs(du) < 0.5 and abs(dv) < 0.5:
            break
        t0 = list(view.Translation3.ArrayData)
        step = 0.01
        ref = extremes[0]
        base = apply_row(matrix_of(view.Transform), ref)
        view.Translation3 = mu.CreateVector([t0[0] + step, t0[1], t0[2]])
        px = apply_row(matrix_of(view.Transform), ref)
        view.Translation3 = mu.CreateVector([t0[0], t0[1] + step, t0[2]])
        py = apply_row(matrix_of(view.Transform), ref)
        a = (px[0] - base[0]) / step
        b = (py[0] - base[0]) / step
        c = (px[1] - base[1]) / step
        d = (py[1] - base[1]) / step
        det = a * d - b * c
        if abs(det) < 1e-9:
            view.Translation3 = mu.CreateVector(t0)
            raise RuntimeError("Translation does not move the view")
        dx = (du * d - b * dv) / det
        dy = (a * dv - c * du) / det
        view.Translation3 = mu.CreateVector([t0[0] + dx, t0[1] + dy, t0[2]])
    u0, u1, v0, v1 = extents()
    return {
        "center_error_px": [round(width / 2.0 - (u0 + u1) / 2.0, 2), round(height / 2.0 - (v0 + v1) / 2.0, 2)],
        "fill": [round((u1 - u0) / eff_w, 3), round((v1 - v0) / eff_h, 3)],
        "view": [width, height],
    }

host = model
if os.path.normcase(host.GetPathName()) != os.path.normcase(args["assembly"]):
    raise RuntimeError("Assembly identity changed")
if host.GetSaveFlag() or host.GetActiveSketch2() is not None:
    raise RuntimeError("Do not interrupt an assembly edit")
part = sw.IModelDoc2(swApp.GetOpenDocumentByName(args["path"]))
if not part or os.path.normcase(part.GetPathName()) != os.path.normcase(args["path"]):
    raise RuntimeError("Could not resolve requested document")
if part.GetSaveFlag():
    raise RuntimeError("The document has an unsaved edit")
original = swApp.ActiveDoc
prior_path = original.GetPathName() if original is not None else ""
prior_title = original.GetTitle() if original is not None else ""
was_visible = part.Visible
is_part = part.GetType() == 1
if prior_path != host.GetPathName() and prior_path != part.GetPathName():
    raise RuntimeError("The user is in another SOLIDWORKS document")
points = [tuple(p) for p in args["points"]]
mu = swApp.GetMathUtility()
start = time.monotonic()
was_opened = False
old_state = None
captured = []
framing = []
try:
    if prior_path != part.GetPathName():
        active, error = swApp.ActivateDoc3(part.GetTitle(), False, 0, 0)
        if not active or active.GetPathName() != part.GetPathName():
            raise RuntimeError("Could not activate document: " + str(error))
        was_opened = not was_visible
    view = part.ActiveView
    if not view:
        raise RuntimeError("No current viewport")
    old_state = (list(view.Orientation3.ArrayData), list(view.Translation3.ArrayData), view.Scale2, int(view.DisplayMode))
    out_aspect = float(args["width"]) / float(args["height"])
    for shot in args["shots"]:
        path = shot["file"]
        if os.path.exists(path):
            if args.get("overwrite"):
                os.remove(path)
            else:
                raise RuntimeError("Existing output. Read before retrying.")
        if int(view.DisplayMode) != shot["mode"]:
            view.DisplayMode = shot["mode"]
        view.Orientation3 = mu.CreateTransform(shot["matrix"])
        view.Scale2 = old_state[2]
        view.Translation3 = mu.CreateVector(old_state[1])
        fit = frame_view(view, points, args["fill"], out_aspect, mu)
        part.GraphicsRedraw2()
        ok = part.SaveBMP(path, args["width"], args["height"])
        if not ok or not os.path.isfile(path) or os.path.getsize(path) < 4096:
            raise RuntimeError("No usable capture for " + shot["name"])
        orientation = list(view.Orientation3.ArrayData)
        captured.append([shot["no"], round(max(abs(orientation[j] - shot["matrix"][j]) for j in range(9)), 7), int(view.DisplayMode)])
        framing.append([shot["no"], fit["center_error_px"], fit["fill"], fit["view"]])
finally:
    if old_state is not None:
        if int(view.DisplayMode) != old_state[3]:
            view.DisplayMode = old_state[3]
        view.Orientation3 = mu.CreateTransform(old_state[0])
        view.Scale2 = old_state[2]
        view.Translation3 = mu.CreateVector(old_state[1])
        part.GraphicsRedraw2()
    dirty = part.GetSaveFlag()
    if was_opened and is_part and not dirty:
        swApp.CloseDoc(part.GetTitle())
    if prior_title and (not swApp.ActiveDoc or swApp.ActiveDoc.GetPathName() != prior_path):
        swApp.ActivateDoc3(prior_title, False, 0, 0)
result = {"captured": captured, "framing": framing, "was_visible": was_visible,
          "dirty": dirty, "host_dirty": host.GetSaveFlag(),
          "elapsed": round(time.monotonic() - start, 2),
          "returned_to_previous": swApp.ActiveDoc.GetPathName() == prior_path}
