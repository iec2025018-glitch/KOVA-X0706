# Yosemite RL trials — videos

These come from `rlbridge/rl_yosemite_trial.sh` run with `REC=1`. The recorder is headless: camera sensors inside Gazebo
Sim 10, read over gz-transport (`masqiller_tests/rec/sim_rec.py`). There is no GUI and no screen grab.

- **Main picture:** a follow camera, behind and above the robot.
- **Inset ("section view"):** a fixed camera aimed at the test section.
  - rocks: lane u 6.5→11.5, granite rocks at u 8.6–10
  - steps: kerbs at u 25.6 / 27.8 / 30.0
- **Top bar:** run tag, sim time, lane position u, live real-time factor.
- **Green/red line:** the run, then the verdict. The last 2 s are an end card with PASS/FAIL.
- **Speed:** frames are paced on **sim time** (10 frames per sim second, 10 fps playback), so the robot moves at its
  real speed even when the simulator ran at 0.1–0.5× real time.

| File | Run tag | What it shows | Result |
|---|---|---|---|
| rocks_baseline_rec_test_base.mp4 | rec_test_base | Rocks section, scripted controller only (BASELINE=1, no RL): the reference the policy has to beat. This was also the recorder's acceptance test | PASS: u 6.5 → 12.4, passed u 11.0 after 10.8 sim s, no mission_failed |
| steps_baseline_rec_test_steps_base.mp4 | rec_test_steps_base | Kerb-steps section, scripted controller only (BASELINE=1): the robot reaches the first 40 mm kerb at u 25.6, then the recoveries (lift memory / step up) repeat until the mission gives up. Second recorder test, the FAIL case | FAIL: max u 25.70 (pass needs 31.8), mission_failed: too_many_recoveries after 38 sim s |
