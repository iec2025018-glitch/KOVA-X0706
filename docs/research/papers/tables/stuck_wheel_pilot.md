# Gazebo stuck-wheel pilot (SIMULATION, n = 1 per cell)

| ver | motor | course | strategy | trapped | depth_est | success | t_escape | sub | peak_roll | peak_pitch | peak_i_motor | energy_j | exit | reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| pre-v3 | m330 | P30 | base | 1 | 0.016 | 1 | 1.53 | reverse | 2.1 | 4.7 | 1.18 | 568.8 |  | reverse |
| pre-v3 | m330 | P30 | escape | 1 | 0.016 | 1 | 20.41 |  | 2.8 | 6.4 | 1.2 | 1612.5 | retrace_outward | placed (h_rel -0.000) |
| pre-v3 | m330 | P45 | base | 1 | 0.045 | 0 |  | end | 14.7 | 25.9 | 1.19 | 4561.9 |  | chain_exhausted |
| pre-v3 | m330 | P45 | escape | 1 | 0.045 | 1 | 20.15 |  | 2.8 | 4.8 | 1.03 | 1865.0 | retrace_outward | placed (h_rel -0.000) |
| pre-v3 | m330 | P60 | base | 1 | 0.061 | 0 |  | end | 14.3 | 24.2 | 1.37 | 4761.5 |  | chain_exhausted |
| pre-v3 | m330 | P60 | escape | 1 | 0.061 | 1 | 22.33 |  | 4.4 | 7.4 | 0.94 | 2083.0 | outward | placed (h_rel 0.000) |
| pre-v3 | m107enc | P30 | base | 0 |  | 0 |  |  | 0.0 | 0.0 | 0.82 | 530.6 |  | not_trapped |
| pre-v3 | m107enc | P30 | escape | 0 |  | 0 |  |  | 0.0 | 0.0 | 0.85 | 545.2 |  | not_trapped |
| pre-v3 | m107enc | P45 | base | 1 | 0.045 | 1 | 1.39 | reverse | 3.1 | 5.3 | 1.18 | 514.6 |  | reverse |
| pre-v3 | m107enc | P45 | escape | 1 | 0.045 | 0 |  |  | 14.2 | 26.0 | 1.17 | 6467.7 | outward | budget |
| pre-v3 | m107enc | P60 | base | 1 | 0.061 | 1 | 1.53 | reverse | 5.0 | 8.6 | 1.11 | 612.3 |  | reverse |
| pre-v3 | m107enc | P60 | escape | 1 | 0.061 | 0 |  |  | 14.5 | 25.6 | 1.11 | 6311.8 | retrace | budget |
| v3 | m330 | SOFT | base | 0 |  | 0 |  |  | 0.0 | 0.0 | 1.18 | 1081.0 |  | not_trapped |
| v3 | m330 | SOFT | escape | 0 |  | 0 |  |  | 0.0 | 0.0 | 1.17 | 1184.9 |  | not_trapped |
| v3 | m107enc | SOFT | base | 0 |  | 0 |  |  | 0.0 | 0.0 | 0.86 | 516.8 |  | not_trapped |
| v3 | m107enc | SOFT | escape | 0 |  | 0 |  |  | 0.0 | 0.0 | 0.96 | 531.6 |  | not_trapped |
| v3 | m330 | P30 | escape | 1 | 0.016 | 1 | 20.51 |  | 2.6 | 4.3 | 1.18 | 1632.0 | retrace_outward | placed (h_rel 0.000) |
| v3 | m330 | P45 | escape | 1 | 0.045 | 1 | 20.47 |  | 2.8 | 4.7 | 1.17 | 1723.4 | retrace_outward | placed (h_rel 0.000) |
| v3 | m330 | P60 | escape | 1 | 0.061 | 1 | 20.26 |  | 4.3 | 7.2 | 1.14 | 1804.9 | retrace_outward | placed (h_rel 0.000) |

- P30/P45/P60 = pothole lanes (nominal 30/45/60 mm); SOFT = soil-model pocket (robot was not trapped there).
- base = current mission_bt chain (reverse 5 s, push-pull 10 s, unload+reverse 14 s, traction vector 14 s); escape = stuck_escape.py (orient, lean, tripod, check, pull, place, restore, verify).
- energy_j = battery energy over the whole trial incl. 22 W electronics (not escape-only).
- One trial per cell: these are existence proofs, not rates. The GM37-555 (sim default) rows are still running.
