import math, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
p = np.linspace(0.5, 16, 200)
fig, ax = plt.subplots(figsize=(7, 4.2))
for h, lab, c in ((0.535, 'top mount, plane 0.535 m (lift 0)', '#1f5fa8'), (0.615, 'top mount, plane 0.615 m (lift 80 mm)', '#6c9fd8'),
                  (0.30, 'front bumper, plane 0.30 m (not chosen)', '#c0703a')):
    ax.plot(p, h / np.tan(np.radians(p)), color=c, lw=2, label=lab)
ax.axhline(5, color='0.4', ls='--', lw=1); ax.text(15.8, 5.15, '5 m', ha='right', color='0.3')
ax.axhline(12, color='0.4', ls=':', lw=1); ax.text(15.8, 12.25, 'A1M8 max range 12 m', ha='right', va='bottom', color='0.3', fontsize=8)
for s, deg in ((20, 4.1), (40, 8.2), (60, 12.3)):
    ax.axvline(deg, color='0.75', lw=1); ax.text(deg + 0.1, 17.5, f'{s} mm step\nunder a wheel pair', fontsize=7, color='0.35', va='top')
ax.set_ylim(0, 18); ax.set_xlim(0.5, 16)
ax.set_xlabel('body pitch relative to the ground ahead (deg)'); ax.set_ylabel('phantom floor in /scan at (m)')
ax.set_title('RPLIDAR A1M8 scan plane: where the floor enters the scan')
ax.legend(frameon=True, framealpha=0.95, edgecolor='none', fontsize=8, loc='center right', bbox_to_anchor=(1, 0.45)); ax.grid(alpha=0.25)
fig.tight_layout(); fig.savefig('fig_lidar2d_pitch.png', dpi=130)
