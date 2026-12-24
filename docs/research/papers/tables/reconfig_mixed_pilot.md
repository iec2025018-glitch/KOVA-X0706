# Gazebo mixed course (gap, rock, 25 deg side slope, ditch), JGB37-520 330 rpm motor (SIMULATION, 11 Dec)

| file | mode | rep | outcome | success | x_end | min_margin | peak_roll | peak_pitch | min_gap_clear_mm | slip_onsets | stuck_onsets | blocked_onsets | bt_stuck | impassable | margin_crit |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| mixed.csv | anticipatory | 1 | failed | 0 | -0.64 | 31.3 | 0.38 | 1.45 |  | 4 | 4 | 0 | 5 | 0 | 0 |
| mixed.csv | reactive | 1 | failed | 0 | 0.14 | 31.0 | 0.48 | 1.42 |  | 10 | 4 | 0 | 5 | 0 | 0 |
| mixed.csv | fixed_home | 1 | failed | 0 | 0.51 | 30.0 | 0.03 | 5.49 | -78.5 | 0 | 0 | 4 | 5 | 0 | 0 |
| mixed.csv | fixed_narrow_high | 1 | failed | 0 | 5.19 | 8.8 | 19.25 | 2.96 | 18.4 | 0 | 0 | 0 | 5 | 0 | 0 |
| mixed2.csv | anticipatory | 2 | failed | 0 | 0.31 | 31.1 | 0.47 | 1.13 |  | 0 | 0 | 0 | 1 | 0 | 0 |
| mixed2.csv | reactive | 2 | failed | 0 | 0.01 | 35.0 | 0.09 | 0.33 |  | 0 | 0 | 0 | 1 | 0 | 0 |
| mixed2.csv | fixed_home | 2 | failed | 0 | 0.0 | 35.1 | 0.0 | 0.11 |  | 0 | 0 | 0 | 1 | 0 | 0 |
| mixed2.csv | fixed_narrow_high | 2 | failed | 0 | 0.02 | 27.7 | 0.33 | 0.49 |  | 0 | 0 | 0 | 1 | 0 | 0 |
| mixed3.csv | anticipatory | 3 | failed | 0 | 9.89 | 12.7 | 20.12 | 18.71 | 20.6 | 0 | 22 | 19 | 1 | 1 | 0 |
| mixed3.csv | reactive | 3 | timeout | 0 | -0.0 | 25.8 | 0.55 | 5.38 |  | 0 | 0 | 0 | 0 | 0 | 0 |
| mixed3.csv | fixed_home | 3 | timeout | 0 | -0.01 | 25.8 | 0.52 | 5.38 |  | 0 | 0 | 0 | 0 | 0 | 0 |
| mixed3.csv | fixed_narrow_high | 3 | failed | 0 | 5.49 | 8.8 | 19.19 | 2.68 | 26.7 | 0 | 0 | 0 | 5 | 0 | 0 |
| mixed4.csv | reactive | 4 | failed | 0 | 9.89 | 9.0 | 19.16 | 21.11 | 20.4 | 4 | 22 | 14 | 2 | 3 | 0 |
| mixed4.csv | fixed_home | 4 | failed | 0 | 0.98 | 30.4 | 0.03 | 5.36 | -73.1 | 0 | 0 | 20 | 5 | 0 | 0 |
| mixed_b4.csv | anticipatory | 6 | failed | 0 | 9.93 | 12.5 | 24.7 | 19.01 | 12.5 | 10 | 0 | 28 | 4 | 11 | 0 |
| mixed_b4.csv | reactive | 6 | failed | 0 | 2.75 | 28.7 | 0.45 | 4.57 | -75.1 | 16 | 0 | 20 | 5 | 0 | 0 |
| mixed_b4.csv | fixed_home | 6 | failed | 0 | 0.98 | 30.9 | 0.2 | 4.7 | -75.2 | 0 | 0 | 20 | 5 | 0 | 0 |
| mixed_b4.csv | fixed_narrow_high | 6 | failed | 0 | 9.93 | 6.1 | 27.84 | 23.82 | 25.8 | 18 | 0 | 16 | 1 | 0 | 4 |

- No mode finished the course with the 330 rpm motor (drive torque limited); x_end = progress (m).
- Superseded by the policyfix code and the GM37-555 default; these rows motivate the motor-aware design but are NOT the paper results. Re-run requested in PLAN.md.
- min_gap_clear_mm < 0 = collision with the passage walls (fixed widths too wide).
