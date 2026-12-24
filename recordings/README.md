# Recordings — 25 Dec 2026 night run

Three separate sets. Each folder has its own README listing every video: what it shows, the run, the controller/policy and the result.

| Folder | What | Simulator |
|---|---|---|
| [rl_mujoco/](rl_mujoco/) | RL policies vs the scripted controller, task by task (stuck wheel, ditch, steps, slope ...) | MuJoCo fast sim (the RL training sim) |
| [yosemite_rl/](yosemite_rl/) | RL skills inside the full ROS 2 stack in the Yosemite world (rocks section, kerb-steps section), scripted baseline vs RL | Gazebo Sim 10, headless camera |
| [sims/](sims/) | Other sim tests: the combined all-fixes Yosemite run, the grass (meadow) run, fault tests | Gazebo Sim 10, headless camera |

All Gazebo videos are paced on simulation time, so playback shows the robot at its real speed even though the simulator ran slower than real time.
Older demo takes (12 and 24 Dec) are in tests/masqiller_tests/planning/demo/videos/ (files over 40 MB are not uploaded).
