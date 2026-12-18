
import os, sys, re, subprocess, ctypes

def windows():
    tree = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
    found = []
    for line in tree.splitlines():
        match = re.match(r'\s+(0x[0-9a-f]+) "(.*)": \(.*\)\s+(\d+)x(\d+)\+(-?\d+)\+(-?\d+)', line)
        if match:
            found.append((int(match.group(1), 16), match.group(2), int(match.group(3)), int(match.group(4))))
    return found

def find(pattern):
    hits = [w for w in windows() if re.search(pattern, w[1]) and w[2] > 200 and w[3] > 200]
    return max(hits, key=lambda w: w[2] * w[3]) if hits else None

def move_resize(wid, x, y, w, h):
    x11 = ctypes.cdll.LoadLibrary("libX11.so.6")
    x11.XOpenDisplay.restype = ctypes.c_void_p
    display = x11.XOpenDisplay(None)
    if not display:
        raise SystemExit("cannot open display")
    x11.XMoveResizeWindow(ctypes.c_void_p(display), ctypes.c_ulong(wid), ctypes.c_int(x), ctypes.c_int(y),
                          ctypes.c_uint(w), ctypes.c_uint(h))
    x11.XRaiseWindow(ctypes.c_void_p(display), ctypes.c_ulong(wid))
    x11.XFlush(ctypes.c_void_p(display))
    x11.XCloseDisplay(ctypes.c_void_p(display))

if __name__ == "__main__":
    command = sys.argv[1]
    if command == "list":
        for w in windows():
            print(hex(w[0]), repr(w[1]), w[2], w[3])
    elif command == "fit":
        hit = find(sys.argv[2])
        if not hit:
            raise SystemExit(2)
        move_resize(hit[0], 0, 0, int(sys.argv[3]), int(sys.argv[4]))
        print("fitted", hex(hit[0]), hit[1])
    elif command == "place":
        hit = find(sys.argv[2])
        if not hit:
            raise SystemExit(2)
        move_resize(hit[0], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6]))
        print("placed", hex(hit[0]), hit[1])
    elif command == "grab":
        os.environ["QT_QPA_PLATFORM"] = "xcb"
        from PyQt5.QtWidgets import QApplication
        app = QApplication(sys.argv[:1])
        target = 0
        if len(sys.argv) > 3:
            hit = find(sys.argv[3])
            if not hit:
                raise SystemExit(2)
            target = hit[0]
        pixmap = app.primaryScreen().grabWindow(target)
        image = pixmap.toImage()
        print("saved", pixmap.save(sys.argv[2], "PNG"), pixmap.width(), pixmap.height())
