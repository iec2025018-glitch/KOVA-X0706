#!/usr/bin/env python3
"""Physics variants of ../flat_2ms.sdf (flat masqiller_test world) for the RTF profile -> worlds/flat_<v>.sdf"""
import pathlib, re
H = pathlib.Path(__file__).resolve().parent
src = (H.parent / 'flat_2ms.sdf').read_text()
PH = re.search(r'    <physics name="2ms" type="ignored">.*?</physics>\n', src, re.S)
def phys(step=0.002, det=None, solver=None, iters=None, maxc=None, rtf=1.0):
    dart = ''
    if det or solver:
        dart = '      <dart>' + (f'<collision_detector>{det}</collision_detector>' if det else '') + \
               (f'<solver><solver_type>{solver}</solver_type></solver>' if solver else '') + '</dart>\n'
    return (f'    <physics name="v" type="dart">\n      <max_step_size>{step}</max_step_size>\n'
            f'      <real_time_factor>{rtf}</real_time_factor>\n' + dart +
            (f'      <ode><solver><iters>{iters}</iters></solver></ode>\n' if iters else '') +
            (f'      <max_contacts>{maxc}</max_contacts>\n' if maxc else '') + '    </physics>\n')
V = dict(s2=phys(), s1=phys(step=0.001), pgs=phys(det='ode', solver='pgs'), bullet=phys(det='bullet'),
         pgs_it10=phys(det='ode', solver='pgs', iters=10), dz_it10=phys(iters=10), mc4=phys(maxc=4),
         yos=phys(det='ode', solver='pgs', iters=30), s2_uncap=phys(rtf=0))
for k, p in V.items():
    (H / 'worlds' / f'flat_{k}.sdf').write_text(src[:PH.start()] + p + src[PH.end():])
print(' '.join(V))
