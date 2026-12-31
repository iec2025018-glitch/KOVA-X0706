#!/usr/bin/env python3
"""New test arena for Nav2 (never used for tuning). Writes plan_arena.sdf; BOXES = name: (cx, cy, sx, sy)."""
import os, re
HERE = os.path.dirname(os.path.abspath(__file__))
G = float(os.environ.get('GAPHALF', 0.31))   # half width of the opening in the wall at x 15.5
def wall(x0, x1, y0, y1): return ((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0)
BOXES = {
    'out_n': wall(-3, 22, 6.0, 6.1), 'out_s': wall(-3, 22, -6.1, -6.0), 'out_w': wall(-3.1, -3, -6, 6), 'out_e': wall(22, 22.1, -6, 6),
    'b1': (2.5, 0.1, 0.6, 0.6), 'b2': (4.5, -1.2, 0.5, 1.2), 'b3': (5.0, 1.4, 1.0, 0.4), 'b4': (6.5, -0.2, 0.4, 0.4),
    'u_back': wall(10.5, 10.7, -1.5, 1.5), 'u_n': wall(8.5, 10.5, 1.3, 1.5), 'u_s': wall(8.5, 10.5, -1.5, -1.3),
    # gap wall at x 15.5: one 0.62 m opening (home width 0.72, narrowest 0.48)
    'gap_n': wall(15.4, 15.6, G, 6), 'gap_s': wall(15.4, 15.6, -6, -G),
    # closed room in the SE corner: only a 0.40 m opening (narrower than the robot)
    'room_w1': wall(17.0, 19.3, -3.1, -3.0), 'room_w2': wall(19.7, 22, -3.1, -3.0), 'room_x': wall(17.0, 17.1, -6, -3.0),
}
if __name__ == '__main__':
    src = open(os.path.join(HERE, '..', 'nav', 'flat_walled.sdf')).read()
    head = src[:src.index('<model name="kerb_60mm">')].replace('masqiller_test', 'plan_arena')
    models = ''.join(
        f'<model name="{n}"><static>true</static><pose>{x} {y} 0.3 0 0 0</pose><link name="l">'
        f'<collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} 0.6</size></box></geometry></collision>'
        f'<visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} 0.6</size></box></geometry><material><diffuse>0.7 0.4 0.3 1</diffuse></material></visual></link></model>\n'
        for n, (x, y, sx, sy) in BOXES.items())
    open(os.path.join(HERE, 'plan_arena.sdf'), 'w').write(head + models + '  </world>\n</sdf>\n')
