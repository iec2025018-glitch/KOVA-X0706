import numpy as np, offline_lib as L, vibration_model as V
g0 = V.mount_gain
base = L.run()[0]
road = (V.MOTOR_A, V.MOTOR_G); 
for z in (0.15, 0.4):
    for fn in (5, 8, 12, 20, 40, 100):
        V.mount_gain = lambda f, n, zeta=0.15, z=z: g0(f, n, z)
        a = L.run(fn=fn)[0]; al = L.run(fn=fn, filt='lp')[0]
        print(f'mount {fn:3d} Hz damping {z:.2f}: accel rms {a:.3f} ({100*(1-a/base):4.0f} % less), with low-pass {al:.3f} ({100*(1-al/base):4.0f} % less), static sag {9810/(2*np.pi*fn)**2:.1f} mm')
V.mount_gain = g0
ra = V.ROAD_A; V.ROAD_A = V.ROAD_G = 0.0
m = L.run()[0]; print(f'motor part alone {m:.3f}; on a 12 Hz mount {L.run(fn=12)[0]:.3f}, low-pass {L.run(filt="lp")[0]:.3f}, notch+low-pass {L.run(filt="notch")[0]:.3f}')
