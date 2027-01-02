#!/usr/bin/env python3
"""Printable brackets and 555 motor-mount parts, generated 31 Dec 2026 (change: mechanical fixes).

New files only; no CAD export is changed. Output: ../meshes/cad_new/*.stl, millimetres.
Sensor brackets are in the base_link frame (x forward, y left, z up). Motor parts are in the front-left wheel-carrier
frame (origin on the wheel axis, motor axis along y at x 82, z 7). Holes and pilot sizes are proposals: check them against
the boards actually bought. Nothing here is verified on hardware; the overlapping solids in one STL are unioned by the slicer.
"""
import os, struct
import numpy as np

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', 'cad_new')
N = 48


def prism(outer, inner, a0, a1, axis=2):
    """Solid between two contours with the same number of points (2-D), extruded from a0 to a1 along `axis`.
    inner=None makes a solid plate from a convex contour. closed rings only."""
    u, v = {0: (1, 2), 1: (2, 0), 2: (0, 1)}[axis]
    def p(q, a):
        r = np.zeros(3); r[u], r[v], r[axis] = q[0], q[1], a
        return r
    T = []
    def quad(a, b, c, d):
        T.append((a, b, c)); T.append((a, c, d))
    n = len(outer)
    c = np.mean(outer, axis=0)
    for i in range(n):
        j = (i + 1) % n
        quad(p(outer[i], a0), p(outer[j], a0), p(outer[j], a1), p(outer[i], a1))
        if inner is None:
            T.append((p(c, a1), p(outer[i], a1), p(outer[j], a1)))
            T.append((p(c, a0), p(outer[j], a0), p(outer[i], a0)))
        else:
            quad(p(inner[j], a0), p(inner[i], a0), p(inner[i], a1), p(inner[j], a1))
            quad(p(outer[i], a1), p(outer[j], a1), p(inner[j], a1), p(inner[i], a1))
            quad(p(outer[j], a0), p(outer[i], a0), p(inner[i], a0), p(inner[j], a0))
    return np.array(T)


def circle(cx, cy, r, a0=0.0, a1=2 * np.pi, n=N):
    t = np.linspace(a0, a1, n, endpoint=False)
    return np.stack([cx + r * np.cos(t), cy + r * np.sin(t)], 1)


def box(x0, x1, y0, y1, z0, z1):
    return prism(np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], float), None, z0, z1)


def boss(cx, cy, half_x, half_y, r_hole, a0, a1, axis=2):
    """Rectangular pad with one round hole (coordinates in the plane normal to `axis`)."""
    c = circle(cx, cy, r_hole)
    d = c - (cx, cy)
    s = 1.0 / np.maximum(np.abs(d[:, 0]) / half_x, np.abs(d[:, 1]) / half_y)
    return prism((cx, cy) + d * s[:, None], c, a0, a1, axis)


def arc(cx, cz, ri, ro, t0, t1, y0, y1, n=32):
    """Part of a ring around an axis along y, angle measured from +x towards +z."""
    T = []
    ang = np.radians(np.linspace(t0, t1, n + 1))
    for a, b in zip(ang[:-1], ang[1:]):
        q = np.array([(cz + ro * np.sin(a), cx + ro * np.cos(a)), (cz + ro * np.sin(b), cx + ro * np.cos(b)),
                      (cz + ri * np.sin(b), cx + ri * np.cos(b)), (cz + ri * np.sin(a), cx + ri * np.cos(a))])
        T.append(prism(q, None, y0, y1, axis=1))
    return np.vstack(T)


def tilted_plate(centre, pitch_down_deg, t, w, h, sign=1):
    """Plate of thickness t, width w (along y), height h, its normal pitched down; sign=-1 faces rearwards."""
    T = box(-t / 2, t / 2, -w / 2, w / 2, -h / 2, h / 2)
    a = np.radians(pitch_down_deg)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    T = T @ R.T
    if sign < 0:
        T = (T * (-1, -1, 1))
    return T + np.array(centre, float)


def mirror(T, mx=1, my=1):
    M = T * (mx, my, 1)
    return M[:, ::-1] if mx * my < 0 else M


def parts():
    P = {}
    # 1 IMU plate: bridges the 80 x 120 mm hole in the floor plate (floor top z 6). Sensors at z 30.
    # Posts stop at z 22; a soft grommet (about 3.5 mm) sits between post and plate (plate z 25.5..28.5).
    post = [boss(x, y, 6, 6, 1.6, 6, 22) for x in (-47, 47) for y in (-45, 45)]
    P['imu_posts'] = np.vstack(post)
    P['imu_plate'] = np.vstack([box(-41, 41, -51, 51, 25.5, 28.5)] + [boss(x, y, 6, 6, 3.2, 25.5, 28.5) for x in (-47, 47) for y in (-45, 45)])
    # 2 LiDAR: rails on the top frame (z 323) from the x -80 bar to the rear bar, two 16 mm tubes, plate over the inverted L2.
    rails, clamps = [], []
    for y in (-55, 55):
        rails.append(box(-180, -76, y - 10, y + 10, 323, 328))
        clamps.append(boss(-115, y, 9, 9.6, 8.1, 328, 348))
        clamps.append(boss(-115, y, 9, 9.6, 8.1, 474, 494))
    P['lidar_base'] = np.vstack(rails + clamps[0::2])
    P['lidar_top'] = np.vstack([box(-125, -20, -65, 65, 494, 500)] + clamps[1::2])
    P['lidar_tubes_reference'] = np.vstack([boss(-115, y, 8, 8, 6.5, 328, 494) for y in (-55, 55)])
    # 3 camera: spacer that fills the gap between the deck (z 320) and the CAD yoke (z 325.5).
    P['camera_yoke_spacer'] = np.vstack([box(182.5, 199, -42, 42, 320, 325.5)])
    # 4 rear camera (IMX219): flange on the two rear posts at y +-30, arm, board plate tilted 20 deg down.
    P['rear_camera_bracket'] = np.vstack([box(-199, -194.8, -40, 40, 284, 316), box(-207, -198, -13, 13, 296, 304),
                                          tilted_plate((-208.5, 0, 300), 20, 3, 28, 30, sign=-1)])
    # 5 cliff ToF, front-left: strap from the guide block's outer face (x 211) back to the sensor at (231.7, 238, 69.7).
    fl = np.vstack([box(211, 215, 289, 298, 62, 90), box(211, 219, 232, 290, 76, 82),
                    box(219, 238, 232, 244, 76, 82),
                    tilted_plate((229.6, 238, 73.3), 60, 2.5, 18, 13)])
    for n, mx, my in (('fl', 1, 1), ('fr', 1, -1), ('bl', -1, 1), ('br', -1, -1)):
        P['cliff_tof_bracket_' + n] = mirror(fl, mx, my)
    # 6 motor: GM37-555 (37 mm can) instead of the 33 mm motor the CAD carrier holds. Axis (x 82, z 7).
    ears = [boss(82 + s * 24, -6, 4, 3, 1.7, 7, 12) for s in (-1, 1)]     # M3 along z, moved from x +-19 to +-24
    P['motor555_strap'] = np.vstack([arc(82, 7, 18.75, 22.5, 0, 180, -9, -3)] + ears)
    P['motor555_saddle_reference'] = np.vstack([arc(82, 7, 18.75, 21.0, 180, 360, -9, -3)])
    P['motor555_rear_cup'] = np.vstack([arc(82, 7, 19.0, 21.0, 0, 360, -52, -10, 48),
                                        arc(82, 7, 8.0, 21.0, 0, 360, -54, -52, 48)])   # end cap with 16 mm cable hole
    # v2 (1 Jan 2027, audit): the first LiDAR clamps left a 0.9 mm wall and nothing gripped the tubes. 5 mm wall,
    # split towards -x with two ears for an M3 pinch bolt. The v1 files are kept, superseded.
    def split_clamp(y, z0, z1):
        a = np.radians(np.linspace(189.0, 531.0, 49))
        ring = [prism(np.array([(-115 + 13 * np.cos(p), y + 13 * np.sin(p)), (-115 + 13 * np.cos(q), y + 13 * np.sin(q)),
                                (-115 + 8.1 * np.cos(q), y + 8.1 * np.sin(q)), (-115 + 8.1 * np.cos(p), y + 8.1 * np.sin(p))]),
                      None, z0, z1) for p, q in zip(a[:-1], a[1:])]
        ears = [boss((z0 + z1) / 2, -129.5, (z1 - z0) / 2, 4.0, 1.7, y + s0, y + s1, axis=1) for s0, s1 in ((2, 7), (-7, -2))]
        return np.vstack(ring + ears)
    P['lidar_base_v2'] = np.vstack(rails + [split_clamp(y, 328, 348) for y in (-55, 55)])
    P['lidar_top_v2'] = np.vstack([box(-125, -20, -65, 65, 494, 500)] + [split_clamp(y, 474, 494) for y in (-55, 55)])
    # v2 strap: M3 at +-25.5 so that the screw heads clear the arc (v1 at +-24 overlapped it by about 0.65 mm)
    ears2 = [boss(82 + s * 25.5, -6, 4.5, 3, 1.7, 7, 12) for s in (-1, 1)]
    P['motor555_strap_v2'] = np.vstack([arc(82, 7, 18.75, 22.5, 0, 180, -9, -3)] + ears2)
    # 7 (change 66) side-drop ToF, front-left: tongue under the guide block's outer face (y 353), board 65 deg down-outwards.
    #   Sensor at (215, 362, 69.7), the model's tof_fl_side_link at home width and lift 0.
    a = np.radians(65.0)
    board = box(-9, 9, -6.5, 6.5, -1.25, 1.25)                      # local z = beam axis
    R = np.array([[1, 0, 0], [0, np.sin(a), np.cos(a)], [0, -np.cos(a), np.sin(a)]])   # local z -> (0, cos a, -sin a)
    board = board @ R.T + np.array((215, 362 - 2.5 * np.cos(a), 69.7 + 2.5 * np.sin(a)))
    side = np.vstack([box(206, 224, 353, 356, 68, 92), box(206, 224, 355, 362, 74, 78), board])
    for n, mx, my in (('fl', 1, 1), ('fr', 1, -1), ('bl', -1, 1), ('br', -1, -1)):
        P['side_tof_bracket_' + n] = mirror(side, mx, my)
    # 8 (change 66) level front camera (IMX219, 25 x 24 mm board): plate on the chassis front face (x 200), lens at
    #   (214, 0, 300 above base_link). Holes for the board and the face: measure the real ones.
    P['front_camera_bracket'] = np.vstack([box(200, 203, -20, 20, 280, 322), box(203, 208, -13, 13, 286, 289),
                                           box(206, 209, -13, 13, 286, 313)])
    return P


def write_stl(path, T):
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    a = np.zeros(len(T), dtype=[('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    a['n'] = n
    a['v'] = T.reshape(len(T), 9)
    with open(path, 'wb') as f:
        f.write(b'masqiller new part, generated by tools/make_parts.py'.ljust(80, b' ') + struct.pack('<I', len(T)) + a.tobytes())


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    for name, T in parts().items():
        write_stl(os.path.join(OUT, name + '.stl'), T)
        P = T.reshape(-1, 3)
        print(f'{name:28s} {np.round(P.min(0), 1)} {np.round(P.max(0), 1)}')
