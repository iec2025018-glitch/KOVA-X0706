#!/usr/bin/env python3
"""Parametric CAD of a longer corner lift for the rover (CadQuery). Writes STEP + STL for each part and the assembly, checks for overlaps and strength.
  long_lift.py <out dir> [travel mm]         run with the 'cad' environment
Envelope taken from the project's own meshes (front left corner, mm): guide block 91 x 159 x 76, carriage 168 x 118 x 225, screw 184 long, 80 mm travel; the hexagon arm
above the carriage leaves 86 mm of free height, so a one-piece lift can grow to 160 mm of travel. This is a concept design: bolt pattern to the arm must be matched to the original CAD."""
import json, math, os, sys
import cadquery as cq
OUT = os.path.abspath(sys.argv[1]); TR = float((sys.argv[2:3] or ['160'])[0]); os.makedirs(OUT, exist_ok=True)
ROD, ROD_GAP, SCREW, GUIDE_H, PLATE, BUSH_D, BUSH_L = 12.0, 64.0, 8.0, 64.0, 10.0, 21.0, 30.0      # 12 mm hardened rods (hollow), T8 screw with 4 mm lead, LM12UU bushes
CLR = 6.0; ROD_L = TR + GUIDE_H + 2 * PLATE + 2 * CLR; SCREW_L = ROD_L + 8
def plate(w, d, t): return cq.Workplane('XY').box(w, d, t, centered=(True, True, False)).edges('|Z').fillet(6)
# guide block: fixed to the telescopic arm; carries four linear bushes, the screw nut turns with the motor belt
guide = plate(92, 60, GUIDE_H).faces('>Z').workplane().pushPoints([(-ROD_GAP / 2, 0), (ROD_GAP / 2, 0)]).hole(BUSH_D).faces('>Z').workplane().hole(24.0)
guide = guide.cut(cq.Workplane('XZ', origin=(0, 40, GUIDE_H / 2)).pushPoints([(-20, 18), (20, 18), (-20, -18), (20, -18)]).circle(2.75).extrude(80))         # M5 clamp holes through the block
bush = lambda x, z: cq.Workplane('XY', origin=(x, 0, z)).circle(BUSH_D / 2 - .02).circle(ROD / 2 + .02).extrude(BUSH_L)
rods = [cq.Workplane('XY', origin=(x, 0, 0)).circle(ROD / 2).circle(4.0).extrude(ROD_L) for x in (-ROD_GAP / 2, ROD_GAP / 2)]
screw = cq.Workplane('XY').circle(SCREW / 2).extrude(SCREW_L)
nut = cq.Workplane('XY').circle(11.8).extrude(22).cut(cq.Workplane('XY').circle(SCREW / 2 + .05).extrude(22))
bottom = plate(92, 60, PLATE).faces('>Z').workplane().pushPoints([(-ROD_GAP / 2, 0), (ROD_GAP / 2, 0)]).hole(ROD).faces('>Z').workplane().hole(SCREW).faces('<Z').workplane().polarArray(18, 45, 360, 4).hole(4.5)      # holds the steering spindle housing
top = plate(92, 34, PLATE - 2).faces('>Z').workplane().pushPoints([(-ROD_GAP / 2, 0), (ROD_GAP / 2, 0)]).hole(ROD).faces('>Z').workplane().hole(SCREW)
def assembly(lift):
    """lift = how far the wheel is pushed down (0 .. travel); the moving part goes down by lift"""
    z = -lift; g0 = PLATE + CLR + TR - TR; A = cq.Assembly(name=f'long_lift_{TR:.0f}'); up = cq.Location(cq.Vector(0, 0, z)); gz = PLATE + CLR
    A.add(guide, name='guide_block', loc=cq.Location(cq.Vector(0, 0, gz)), color=cq.Color(.2, .35, .7)); A.add(nut, name='nut', loc=cq.Location(cq.Vector(0, 0, gz + 20)), color=cq.Color(.8, .65, .2))
    for k, x in enumerate((-ROD_GAP / 2, ROD_GAP / 2)):
        A.add(rods[k], name=f'rod_{k}', loc=up, color=cq.Color(.8, .8, .82))
        for m, zz in enumerate((1, GUIDE_H - BUSH_L - 1)): A.add(bush(x, 0), name=f'bush_{k}{m}', loc=cq.Location(cq.Vector(0, 0, gz + zz)), color=cq.Color(.5, .5, .5))
    A.add(screw, name='screw', loc=up, color=cq.Color(.6, .6, .6)); A.add(bottom, name='bottom_plate', loc=up, color=cq.Color(.25, .25, .28)); A.add(top, name='top_plate', loc=cq.Location(cq.Vector(0, 0, z + ROD_L - PLATE + 2)), color=cq.Color(.25, .25, .28)); return A
def clash(lift):
    """largest overlap volume (mm3) between parts that move against each other"""
    z = -lift; gz = PLATE + CLR; G = guide.translate((0, 0, gz)); w = 0
    for p in (bottom.translate((0, 0, z)), top.translate((0, 0, z + ROD_L - PLATE + 2)), rods[0].translate((0, 0, z)), rods[1].translate((0, 0, z)), screw.translate((0, 0, z))):
        q = G.intersect(p); w = max(w, q.val().Volume() if q.solids().size() else 0)
    return w
for n, p in dict(guide_block=guide, rod=rods[0], screw=screw, nut=nut, bottom_plate=bottom, top_plate=top).items(): cq.exporters.export(p, f'{OUT}/{n}.step'); cq.exporters.export(p, f'{OUT}/{n}.stl')
for nm, l in (('up', 0), ('down', TR)): assembly(l).export(f'{OUT}/long_lift_{nm}.step')
cmp_ = cq.Compound.makeCompound([s for c in assembly(TR * .5).toCompound().Solids() for s in [c]]); cq.exporters.export(cq.Workplane(obj=cmp_), f'{OUT}/long_lift_half.stl'); cq.exporters.export(cq.Workplane(obj=cmp_), f'{OUT}/long_lift_half.svg', opt=dict(width=700, height=900, projectionDir=(1, -1.3, .55), showHidden=False, strokeWidth=.6))
# weights and strength
V = lambda p: p.val().Volume() / 1e3; al, st, br = 2.70e-3, 7.85e-3, 8.5e-3
new = 2 * V(rods[0]) * st + V(screw) * st + V(bottom) * al + V(top) * al; short = ROD_L - (TR - 80); moving_80 = new * 0 + 2 * V(rods[0]) * st * short / ROD_L + V(screw) * st * (SCREW_L - (TR - 80)) / SCREW_L + V(bottom) * al + V(top) * al
E, Iz = 200e3, math.pi / 64 * (ROD ** 4 - 8.0 ** 4); L = TR + 110 + 60; Fs = 60.0; M = Fs * (TR + 170); sb = M / 2 * (ROD / 2) / Iz; sway = Fs / 2 * (TR + CLR) ** 3 / (3 * E * Iz) + (Fs * 170) / 2 * (TR + CLR) ** 2 / (2 * E * Iz)
dr, lead, mu = 6.2, 4.0, .15; W = 110.0; Pcr = math.pi ** 2 * E * math.pi / 64 * dr ** 4 / (1.0 * (TR + 40)) ** 2; dm = 7.0; T = W * dm / 2 * (lead + math.pi * mu * dm) / (math.pi * dm - mu * lead) / 1000
cl = {f'{l:.0f}': round(clash(l), 1) for l in (0, TR / 2, TR)}
r = dict(travel_mm=TR, rod_length_mm=ROD_L, stowed_height_mm=round(ROD_L), extra_moving_mass_kg_per_corner=round(new - moving_80, 3), part_mass_kg=round(new + V(guide) * al, 3), overlap_mm3_at_lift=cl,
         side_load_case='60 N sideways at the wheel, lift fully out', rod_bending_stress_MPa=round(sb), rod_yield_MPa=1000, sideways_flex_mm=round(sway, 1), screw_load_N=W, screw_buckling_load_N=round(Pcr), screw_buckling_margin=round(Pcr / W, 1),
         motor_torque_needed_Nm=round(T, 3), nema17_torque_Nm='about 0.3 at 300 rpm (typical 0.45 N m holding)', speed_mm_s='20 at 300 rpm with a 4 mm lead')
json.dump(r, open(f'{OUT}/checks.json', 'w'), indent=1); print(json.dumps(r, indent=1))
