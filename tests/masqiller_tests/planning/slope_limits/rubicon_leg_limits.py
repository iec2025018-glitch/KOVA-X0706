#!/usr/bin/env python3
"""Per-leg grade + minimum admissible path length (heightmap, rubicon_offline grid) for the Rubicon gate legs at along-track uphill 2.8 / 2.5 / 2.0 deg (MOTOR_AWARE_NAV_12DEC.md section 6). No sim, no ROS."""
import sys, math, numpy as np
sys.path.insert(0, '/home/asus_kash/swerve_metrics/masqiller_tests/planning/slope_limits')
import rubicon_offline as ro
H = ro.load(); gx, gy = ro.gradients(H, 7)
res = 0.1; x0, x1, y0, y1 = ro.AREA
xs = np.arange(x0, x1 + 1e-9, res); ys = np.arange(y1, y0 - 1e-9, -res)
X, Y = np.meshgrid(xs, ys); GX, GY = ro.sample(gx, X, Y), ro.sample(gy, X, Y)
S = np.degrees(np.arctan(np.hypot(GX, GY))); ok = S < ro.STAB; okn = ro.erode(ok, ro.INSCRIBED / res)
rc = lambda p: (int(round((y1 - p[1]) / res)), int(round((p[0] - x0) / res)))
t = lambda d: math.tan(math.radians(d))
def mk(up):
    tu, td, tl = t(up), t(10.6), t(20.0)
    def f(r, c, dr, dc):
        gxm = 0.5*(GX[r, c]+GX[r+dr, c+dc]); gym = 0.5*(GY[r, c]+GY[r+dr, c+dc])
        ux, uy = dc, -dr; n = math.hypot(ux, uy); al = (gxm*ux+gym*uy)/n
        return al <= tu and -al <= td and abs(gxm*uy-gym*ux)/n <= tl
    return f
pts=[ro.START]+list(ro.GOALS)
print('leg | dh m | straight m | mean deg | max 0.5m-window up deg | min path m @2.8/2.5/2.0 (x straight)')
for i in range(10):
    s,g=pts[i],pts[i+1]; L=math.dist(s,g); dh=ro.height_at(H,*g)-ro.height_at(H,*s)
    n=int(L/0.05); prof=[ro.height_at(H,s[0]+(g[0]-s[0])*k/n,s[1]+(g[1]-s[1])*k/n) for k in range(n+1)]
    w=10; mx=max(math.degrees(math.atan((prof[k+w]-prof[k])/(w*0.05))) for k in range(n-w+1)) if n>w else float('nan')
    out=[]
    for up in (2.8,2.5,2.0):
        o2=okn.copy(); o2[rc(s)]=True; d=ro.dijkstra(o2,mk(up),xs,ys,rc(s),rc(g)); out.append('-' if d is None else f'{d:.1f} ({d/L:.1f}x)')
    print(f'{i+1:2d} | {dh:+.3f} | {L:.2f} | {math.degrees(math.atan(dh/L)):+.1f} | {mx:.1f} | '+' / '.join(out))
