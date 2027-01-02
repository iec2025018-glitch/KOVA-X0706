import os, re, sys
H = os.path.expanduser('~'); M = H + '/swerve_metrics'; K = H + '/KOVA-X0706/docs'
T = '**[Corrected 1 Jan:'
def edit(rel, old, new):
    for base in (M, K):
        p = os.path.join(base, rel)
        if not os.path.exists(p): print('absent', p); continue
        s = open(p).read()
        if new in s: print('already', p); continue
        if s.count(old) != 1: print('NOMATCH', s.count(old), p, old[:60]); continue
        open(p + '.tmp91', 'w').write(s.replace(old, new, 1)); os.chmod(p + '.tmp91', os.stat(p).st_mode); os.replace(p + '.tmp91', p); print('ok', p)

edit('FINAL_REPORT_20261225.md', '| RTF invariance R4/R5 | PASS |',
     '| RTF invariance R4/R5 | ~~PASS~~ **[Corrected 1 Jan: NOT SHOWN.** R4 (default speed) failed `no_false_stop` (stopped twice at the rocks, x 9.16, 3 legs against 4), and R4 and R5 ran different code (R5 had the grass fix v5). The width / lift / lean profiles over the first 24.5 m were within tolerance (21.9 / 8.7 / 3.1 mm).] |')
edit('FINAL_REPORT_20261225.md', '2.3 m driven blind instead of 5.3 m at full speed',
     '~~2.3 m driven blind instead of 5.3 m at full speed~~ **[Corrected 1 Jan: unlike periods were compared. Over the whole 30 s freeze: 3.0 m with the cap, 5.3 m without. From the moment the cap acts (2.3 s in): 2.3 m against 4.6 m.]**')
edit('SIM_CHECK_REPORT_20261226.md', '| 5 | Wind | PASS | 83 N side force: 0.3 mm drift, 3 deg roll |',
     '| 5 | Wind | PASS | 83 N side force: ~~0.3 mm drift~~ **[Corrected 1 Jan: 0.1 mm drift in the logged run (night25/regress_full.log)]**, 3 deg roll. The sim tyres have no sideways give, so real drift will be larger |')
edit('SIM_CHECK_REPORT_20261226.md', 'Thermal constants are placeholders |',
     'Thermal constants are placeholders. **[Checked 1 Jan: 82 s and the 120 C torque (1.10) reproduce from the model. 1.55 / 1.49 N m do NOT: no script was saved, and the model\'s datasheet stall torque is 1.89 N m at 25 C and 1.68 at 45 C. Since 1 Jan the sim also limits current to 5.5 A for 0.5 s, then 3.7 A, which lowers the usable peak.]** |')
edit('STEER_TORQUE_20261231.md', 'about the motor\'s holding torque x 3 with no current or efficiency loss. That is 1.2-2.3 times what the planned 3:1, 1.0-1.4 A setup should give. **Not changed.**',
     'about the motor\'s holding torque x 3 with no current or efficiency loss. That is 1.2-2.3 times what the planned 3:1, 1.0-1.4 A setup should give. ~~**Not changed.**~~ **[Updated 1 Jan: 5:1 steering became the sim default (change 60), because the margins below are too small at 3:1. The table itself was rerun on 1 Jan and reproduces.]**')
edit('change_reasons/53_width_force_limit.md', '| 300 N (default) | off | narrows, **cannot widen back** |',
     '| 300 N (default) | off | ~~narrows, **cannot widen back**~~ **[Corrected 1 Jan from out_default_false.txt: narrows both arms; on widening only the right arm reached 0.108 m, the left stayed at -0.12 m; both then returned to home.]** |')
edit('change_reasons/53_width_force_limit.md', 'even\n300 N per arm could not widen on flat floor.',
     'even\n300 N per arm could not widen ~~on flat floor~~ **[Corrected 1 Jan: one of the two arms; the other did widen]**.')
edit('change_reasons/47_object_recognition.md', 'pipes found in **5**; both close-up pipe cross\n  sections on a white background were missed.',
     'pipes found in **5**; both close-up pipe cross\n  sections on a white background were missed. **[Corrected 1 Jan (rerun gave the same detections): one of the five is a museum photo of 19th-century SMOKING pipes. Of the six photos of the kind of pipe the rover could meet, 4 were found.]**')
edit('change_reasons/55_lidar_blind_sector_and_far_goals.md', '| 0.40 m opening, start 1.3 m from the wall | clean refusal at once, never narrowed (widest route 0.28 m) |',
     '| 0.40 m opening, start 1.3 m from the wall | ~~clean refusal at once~~ **[Corrected 1 Jan from c_gap40_close.txt: refused after 61 sim s and 11.4 m of driving]**, never narrowed (widest route 0.28 m) |')
edit('change_reasons/55_lidar_blind_sector_and_far_goals.md', 'only the close start proves the refusal at the gap itself.',
     'only the close start proves the refusal at the gap itself. **[Corrected 1 Jan: it does not; that run also drove 11.4 m before refusing. No run shows a refusal made at the gap.]**')
