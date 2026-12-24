#!/usr/bin/env python3
"""win.py place | shot <out.png> <title part>: arrange the demo windows / save one (X11 windows, via libX11)."""
import ctypes as C, sys
import numpy as np
X = C.CDLL('libX11.so.6'); P = C.c_void_p; U = C.c_ulong
X.XOpenDisplay.restype = P; X.XDefaultRootWindow.restype = U; X.XDefaultRootWindow.argtypes = [P]
X.XQueryTree.argtypes = [P, U, C.POINTER(U), C.POINTER(U), C.POINTER(C.POINTER(U)), C.POINTER(C.c_uint)]
X.XFetchName.argtypes = [P, U, C.POINTER(C.c_char_p)]
X.XMoveResizeWindow.argtypes = [P, U, C.c_int, C.c_int, C.c_uint, C.c_uint]
X.XGetGeometry.argtypes = [P, U, C.POINTER(U)] + [C.POINTER(C.c_int)] * 2 + [C.POINTER(C.c_uint)] * 4
X.XInternAtom.argtypes = [P, C.c_char_p, C.c_int]; X.XInternAtom.restype = U
X.XFlush.argtypes = [P]; X.XRaiseWindow.argtypes = [P, U]
H = C.CFUNCTYPE(C.c_int, P, P)(lambda a, b: 0); X.XSetErrorHandler(H)
d = X.XOpenDisplay(b':0'); root = X.XDefaultRootWindow(d)


def geo(w):
    r = U(); a, b = C.c_int(), C.c_int(); ww, h, bw, dp = (C.c_uint() for _ in range(4))
    X.XGetGeometry(d, w, C.byref(r), C.byref(a), C.byref(b), C.byref(ww), C.byref(h), C.byref(bw), C.byref(dp))
    return ww.value, h.value, dp.value


def walk(w, out):
    r, p, ch, n = U(), U(), C.POINTER(U)(), C.c_uint()
    if X.XQueryTree(d, w, C.byref(r), C.byref(p), C.byref(ch), C.byref(n)):
        for i in range(n.value):
            nm = C.c_char_p(); X.XFetchName(d, ch[i], C.byref(nm))
            if nm.value:
                out.append((ch[i], nm.value.decode(errors='replace')))
            walk(ch[i], out)
    return out


class XImage(C.Structure):
    _fields_ = [('width', C.c_int), ('height', C.c_int), ('xoffset', C.c_int), ('format', C.c_int), ('data', P),
                ('byte_order', C.c_int), ('unit', C.c_int), ('bit_order', C.c_int), ('pad', C.c_int), ('depth', C.c_int),
                ('bpl', C.c_int), ('bpp', C.c_int)]


def client(part):                          # the app's own window: the deepest named match of useful size
    c = [(w, n) for w, n in walk(root, []) if part.lower() in n.lower() and min(geo(w)[:2]) > 100]
    return c[-1][0] if c else None


def clients(part):
    return [w for w, n in walk(root, []) if part.lower() in n.lower() and min(geo(w)[:2]) > 100]


if sys.argv[1] == 'place':
    ex = bool(clients('Masqiller: shortcoming now') or clients('Masqiller: feature now'))   # explain window: panel moves left
    for part, (x, y, w, h) in {'Gazebo Sim': (0, 64, 958, 520), '- RViz': (960, 64, 958, 520),
                               'Masqiller: vision': (0 if ex else 380, 625, 1120, 560), 'Masqiller: shortcoming now': (1122, 625, 796, 560),
                               'Masqiller: feature now': (1122, 625, 796, 560)}.items():
        for c in clients(part):
            X.XMoveResizeWindow(d, c, x, y, w, h)
    X.XFlush(d); X.XSync.argtypes = [P, C.c_int]; X.XSync(d, 0)
else:
    import cv2
    w = client(sys.argv[3]); W, Hh, _ = geo(w)
    X.XGetImage.restype = C.POINTER(XImage); X.XGetImage.argtypes = [P, U, C.c_int, C.c_int, C.c_uint, C.c_uint, U, C.c_int]
    im = X.XGetImage(d, w, 0, 0, W, Hh, 0xffffffff, 2)
    i = im.contents; a = np.ctypeslib.as_array(C.cast(i.data, C.POINTER(C.c_ubyte)), (i.height, i.bpl)).reshape(i.height, -1, 4)
    cv2.imwrite(sys.argv[2], a[:, :i.width, :3]); print(W, Hh)
