# Yosemite sim speed profile (Y10_speed_profile, 25 Dec 14:30)

Run: the combined Yosemite course (same as Y9_all_fixes). Settings: cropped world, PROFILE=lean, 2 legs, no video,
machine otherwise idle (load 0.2). Verdict: ALL PASS (second full pass after Y9).

| Run | Machine load | Video | RTF |
|---|---|---|---|
| Y9_all_fixes (24 Dec night) | 5–8 (RL training + other sims) | yes | 0.536 |
| Y10_speed_profile | 0.2 | no | **0.879** |

**Finding:** the robot software does not limit Yosemite speed. Load on the machine does. On an idle laptop the same
course runs 64 % faster.

## CPU seconds per process over the run (160.8 sim s)

| Process | CPU s | Share |
|---|---|---|
| gz sim (physics + sensors) | 402 | 39.6 % |
| elevation_mapper | 89 | 8.8 % |
| reconfig_policy | 66 | 6.5 % |
| demo_panel (display only) | 45 | 4.4 % |
| terrain_proprioception | 41 | 4.0 % |
| motor_model | 37 | 3.6 % |
| parameter_bridge | 36 | 3.5 % |
| demo_reconf (lap driver) | 30 | 3.0 % |
| mission_bt | 29 | 2.9 % |
| stability_guard | 28 | 2.8 % |
| explain_window (display only) | 25 | 2.5 % |
| the other 11 nodes | 187 | 18.4 % |
| **total** | 1015 | 6.3 CPU-s per sim-s |

## How to keep Yosemite fast

1. Run Yosemite tests alone: no RL training or second sim alongside.
2. Use `WINDOWS=0` with rs_run.sh for test-only runs. It drops the two display-only windows (7 % of CPU). Keep them
   for demo-like runs.
3. Next code targets, if more speed is needed under load: elevation_mapper (9 %) and reconfig_policy (6.5 %).
