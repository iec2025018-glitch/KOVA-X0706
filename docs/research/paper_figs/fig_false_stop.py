#!/usr/bin/env python3
"""fig_false_stop.py (25 Dec 18:50): rock height vs obstacle-stop rate at map noise sigma 10 mm, before / after
changes 35 (2-of-3 map confirm) + 17 (sigma-discounted stop test). Data: rocks_confirm_eval.py (fix6h/mapfix/eval),
60 consecutive maps, robot standing 0.6 m from a 160 x 80 mm box rock. 'Before' = the live code at 14:30 (helper run),
'after' = the installed code, independent noise per map (conf) and correlated noise rho 0.8 (conf_r8).
The lift clears rocks up to 111 mm: a stop below that line is a false stop."""
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
h = [90, 100, 105, 110, 120]
before = [4, 36, 55, 60, 60]
after = [0, 2, 14, 38, 59]
after_r8 = [0, 2, 7, 43, 59]
pct = lambda v: [100 * x / 60 for x in v]
fig, ax = plt.subplots(figsize=(6.4, 3.8), dpi=150)
ax.axvspan(85, 111, color='#f2f2f2', zorder=0)
ax.axvline(111, color='#888888', lw=1, ls='--', zorder=1)
ax.text(111.5, 30, 'lift limit 111 mm', rotation=90, ha='left', va='center', fontsize=8, color='#555555')
ax.text(86, 104, 'climbable: any stop here is false', fontsize=8, color='#555555', va='top')
for y, c, lab, mk in [(before, '#9a9a9a', 'before (one noisy map acts)', 'o'),
                      (after, '#1f5fbf', 'after (sigma discount + 2-of-3 confirm)', 's'),
                      (after_r8, '#1f5fbf', 'after, correlated map noise (rho 0.8)', None)]:
    ax.plot(h, pct(y), color=c, lw=2, marker=mk, ms=8 if mk else 0, ls='-' if mk else ':', label=lab, zorder=3,
            markeredgecolor='white', markeredgewidth=2 if mk else 0)
ax.set_xlim(85, 122); ax.set_ylim(-3, 106)
ax.set_xlabel('rock height (mm)'); ax.set_ylabel('maps with an obstacle stop (%)')
ax.set_title('False obstacle stops at map noise 10 mm (60 maps per point)', fontsize=10)
for s in ('top', 'right'): ax.spines[s].set_visible(False)
ax.grid(axis='y', color='#e6e6e6', lw=0.8); ax.set_axisbelow(True)
ax.legend(frameon=False, fontsize=8, loc='center left', bbox_to_anchor=(0.0, 0.62))
fig.tight_layout(); fig.savefig('fig_false_stop.png'); print('fig_false_stop.png')
