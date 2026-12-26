import numpy as np
exec(open('dig.py').read().split("print('lidar origin")[0])
H, V = np.meshgrid(np.linspace(-3.14159, 3.14159, 360), np.linspace(-0.1047, 1.5708, 32))
g = np.stack([np.cos(V)*np.cos(H), np.cos(V)*np.sin(H), np.sin(V)], -1).reshape(-1, 3)
ang = np.degrees(np.arccos(np.clip((g * u).sum(1), -1, 1)))[fin]; print('published ray directions vs nominal grid: max deviation deg', ang.max().round(4))
x = P[0][~fin]; print('no-return rays', (~fin).sum(), 'x values', {k: int(n) for k, n in zip(*np.unique(x[:, 0].astype(str), return_counts=True))})
tn, wn = W.cast(o, g @ Rs.T); print('  their nominal hit would be', dict(zip(*np.unique(wn[~fin].astype(str), return_counts=True))), 'el range deg', np.degrees(V.ravel()[~fin]).min().round(1), np.degrees(V.ravel()[~fin]).max().round(1))
e = (mr - tt)[un]; print('unexplained |err| m percentiles 10/50/90/99/max', np.percentile(np.abs(e), [10, 50, 90, 99, 100]).round(3))
grid = who.reshape(32, 360); edge = np.zeros_like(grid, bool)
for ax in (0, 1):
    for s_ in (1, -1): edge |= np.roll(grid, s_, ax) != grid
edge = edge.ravel()
# grazing: how much the true range changes for a 0.2 deg angle error
tx, _ = W.cast(o, (lambda a: a / np.linalg.norm(a, axis=1)[:, None])(dW + np.array([0, 0, np.radians(0.2)])))
sens = np.abs(tx - tt)
for k, m in (('at an object edge', un & edge), ('grazing (0.2 deg moves truth >1 cm)', un & ~edge & (sens > 0.01)), ('other', un & ~edge & (sens <= 0.01))):
    print(f'  {k:38s} {m.sum():4d}', 'median |err| mm', round(float(1000*np.median(np.abs(mr-tt)[m])), 1) if m.any() else '-')
el = np.degrees(V.ravel()[un]); print('elevation of unexplained rays, percentiles', np.percentile(el, [0, 25, 50, 75, 100]).round(1))
