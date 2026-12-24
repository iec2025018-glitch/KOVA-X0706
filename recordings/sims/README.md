# Other sim tests (not RL): videos

These come from `risk_suite/rs_run.sh` (and other harnesses) run with `REC=1`. The recorder is headless: camera sensors
inside Gazebo Sim 10, read over gz-transport (`masqiller_tests/rec/sim_rec.py`). There is no GUI and no screen grab.

- **Main picture:** a follow camera, behind and above the robot.
- **Inset ("section view"):** a fixed camera over the whole lane.
- **Top bar:** run tag, sim time, lane position u, live real-time factor.
- **Status line:** world and injected faults, then the monitor's end line.
- **Speed:** frames are paced on sim time (10 frames per sim second, 10 fps playback), so the robot moves at its
  real speed.
- **Pass/fail:** each run's verdict line is in `risk_suite/runs/<tag>/run.txt`. It comes from `rs_analyze.py`, which
  runs after the video is closed.

| File | Run tag | What it shows | Result |
|---|---|---|---|
| reconf_lap_rec_test_rs.mp4 | rec_test_rs | Flat reconf course, lean profile, no faults, 40 sim s only: lap 1 from u 0 to u 12.6: the 620 mm narrow passage (u 2.5–3.7), the 90 mm tall rocks (u 7.5–9) and the start of the 20° side slope. This was the recorder test for rs_run.sh | Short test run (T_SIM 40). The verdict says progress is PARTIAL by design; started, no_stall, no_false_stop, no_crash and no_segv all PASS |
