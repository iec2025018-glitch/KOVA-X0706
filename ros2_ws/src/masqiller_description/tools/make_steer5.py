#!/usr/bin/env python3
"""5:1 steering parts (2 Jan 2027): 80-tooth GT2 pulley that replaces the CAD 3:1 spur gear, and cutting solids for the
motor slots. Writes ../meshes/cad_new/steer5_*.stl (mm). Same hub as the CAD gear (measured on visual/legFL_steer_1.stl):
bore 15, three 3.3 holes at radius 12 (-90, 30, 150 deg), 8 mm thick. Belt: GT2 6 mm, 188 mm (94 teeth), 16T on the
motor, centre distance 40.9 mm (CAD motor: 40.0). Not printed or fitted."""
import os
import numpy as np
from make_parts import OUT, arc, box, boss, circle, prism, write_stl

PITCH, TEETH, GROOVE_R, DEPTH = 2.0, 80, 0.56, 0.75
PD = TEETH * PITCH / np.pi
RO = PD / 2 - 0.254                     # GT2 outside radius
BORE, HOLE_R, HOLE, RAD = 7.5, 12.0, 1.7, (-90.0, 30.0, 150.0)


def toothed(n=TEETH * 16):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    s = ((t * TEETH / (2 * np.pi) + 0.5) % 1.0 - 0.5) * 2 * np.pi * RO / TEETH      # arc length from groove centre
    cut = np.where(np.abs(s) < GROOVE_R, DEPTH * np.sqrt(np.clip(1 - (s / GROOVE_R) ** 2, 0, 1)), 0.0)
    return np.stack([(RO - cut) * np.cos(t), (RO - cut) * np.sin(t)], 1), t


def ring(r0, r1, z0, z1, n=160):
    return prism(circle(0, 0, r1, n=n), circle(0, 0, r0, n=n), z0, z1)


def hub(z0, z1):
    """bore..14.2 mm with the three screw holes"""
    T = [ring(BORE, 9.8, z0, z1)]
    for a in RAD:
        T.append(boss(HOLE_R * np.cos(np.radians(a)), HOLE_R * np.sin(np.radians(a)), 2.6, 2.6, HOLE, z0, z1))
        t = np.radians(np.linspace(a + 9, a + 111, 40))        # solid ring between this hole and the next
        for p, q in zip(t[:-1], t[1:]):
            quad = np.array([(r * np.cos(u), r * np.sin(u)) for r, u in ((9.7, p), (14.3, p), (14.3, q), (9.7, q))])
            T.append(prism(quad, None, z0, z1))
    return np.vstack(T)


def pulley80():
    outer, t = toothed()
    rim = prism(outer, np.stack([14.2 * np.cos(t), 14.2 * np.sin(t)], 1), 0.8, 7.2)
    return np.vstack([hub(0.0, 8.0), rim, ring(14.2, RO + 1.5, 0.0, 0.8), ring(14.2, RO + 1.5, 7.2, 8.0)])


def slot_cutters():
    """solids to subtract from the carriage motor face (origin on the steering axis, +y towards the motor): the four M3
    holes (31 mm square) and the 23 mm pilot, slid from 39.5 to 42.5 mm so the belt can be tensioned"""
    T = []
    for dx, dy, r in [(sx * 15.5, sy * 15.5, 1.7) for sx in (-1, 1) for sy in (-1, 1)] + [(0, 0, 11.5)]:
        y0, y1 = 39.5 + dy, 42.5 + dy
        T += [box(dx - r, dx + r, y0, y1, 0, 10), prism(circle(dx, y0, r), None, 0, 10), prism(circle(dx, y1, r), None, 0, 10)]
    return np.vstack(T)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    for name, T in (('steer5_pulley80', pulley80()), ('steer5_motor_slots_cutter', slot_cutters())):
        write_stl(os.path.join(OUT, name + '.stl'), T)
        P = T.reshape(-1, 3)
        print(name, len(T), 'bbox', P.min(0).round(2), P.max(0).round(2))
