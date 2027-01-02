#!/usr/bin/env python3
"""Cutter solids for the two wheel-carrier edits that still need doing in CAD (2 Jan 2027). No Fusion on this machine:
these are volumes to SUBTRACT (insert mesh -> Combine -> Cut), not edited carriers. New files only.

Carrier frame, mm: origin on the wheel axle, x forward, y left. Front legs (FL, FR) have the side plate on +y, rear legs
(BL, BR) are the front ones turned 180 deg about z. The *_legFL_mesh file is the same in the frame of
meshes/visual/legFL_carrier_1.stl (mesh = (-(y + 270), x + 270.04, z + 40))."""
import os
import numpy as np
from make_parts import OUT, circle, prism, write_stl

Z_CUT, Z_LOW, R_KEEP = -13.0, -40.0, 14.0


def fork_cut():
    """everything below z = -13 across the whole carrier width, except a 14 mm ring around the axle."""
    xe = np.sqrt(R_KEEP ** 2 - Z_CUT ** 2)
    xs = np.unique(np.concatenate([[-30.0, 112.0], np.linspace(-xe, xe, 17)]))
    top = lambda x: min(Z_CUT, -np.sqrt(max(R_KEEP ** 2 - x * x, 0.0)))
    T = []
    for a, b in zip(xs[:-1], xs[1:]):                       # prism along y; quad in the (z, x) plane
        q = np.array([(Z_LOW, a), (Z_LOW, b), (top(b), b), (top(a), a)])
        T.append(prism(q, None, -30.0, 68.0, axis=1))
    return np.vstack(T)


def bore_cut():
    """37.5 mm motor bore (axis along y at x 82, z 7) plus two M3 pilot holes for motor555_strap_v2."""
    c = circle(7.0, 82.0, 18.75)                            # (z, x)
    T = [prism(c, None, -37.0, 45.0, axis=1)]
    for s in (-1, 1):
        T.append(prism(circle(82 + s * 25.5, -6.0, 1.25), None, -8.0, 7.5, axis=2))
    return np.vstack(T)


def rear(T):
    return T * np.array((-1.0, -1.0, 1.0))


def legfl_mesh(T):
    return np.stack([-(T[..., 1] + 270.0), T[..., 0] + 270.04, T[..., 2] + 40.0], -1)


if __name__ == '__main__':
    for name, T in (('cutter_fork_front', fork_cut()), ('cutter_fork_rear', rear(fork_cut())),
                    ('cutter_motorbore_front', bore_cut()), ('cutter_motorbore_rear', rear(bore_cut())),
                    ('cutter_fork_legFL_mesh', legfl_mesh(fork_cut())), ('cutter_motorbore_legFL_mesh', legfl_mesh(bore_cut()))):
        write_stl(os.path.join(OUT, name + '.stl'), T)
        P = T.reshape(-1, 3)
        # closed solid check: every edge of each convex piece is used twice
        E = {}
        for t in np.round(T, 4):
            for i in range(3):
                k = tuple(sorted((tuple(t[i]), tuple(t[(i + 1) % 3]))))
                E[k] = E.get(k, 0) + 1
        print(name, len(T), 'tris', P.min(0).round(1), P.max(0).round(1), 'open edges:', sum(1 for v in E.values() if v % 2))
