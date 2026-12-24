# RL policies vs the scripted controller: MuJoCo fast sim (25 Dec 2026, ~04:30-05:15)

> **These videos come from the MuJoCo fast sim (`fastsim/mujoco`, the simulator the RL policies are trained in). They are not from Gazebo.**
> The robot model is `masq_mj` (every URDF joint, CAD meshes for display only). The Gazebo / ROS 2 recordings are in [`../yosemite_rl/`](../yosemite_rl/) and [`../sims/`](../sims/).

Each task has two clips of **the same episode**: same seed, same terrain, same motor, same domain randomisation, same sensor noise.
One clip uses the **scripted baseline** (the hand-written controller used as the eval baseline) and the other uses the **best RL policy** for that task.
The two `side_by_side__*.mp4` videos put both clips next to each other on one sim-time clock (left: scripted, right: RL). The episode that finishes first holds its result.

## How to read a clip

* **Line 1:** controller (scripted = blue title, RL = orange title) and the task.
* **Line 2:** this episode's terrain: hole depth and which wheel is stuck, ditch width and depth, kerb or rock height, slope angle, or the Yosemite patch.
* **Line 3:** the controller, with the policy file and its md5.
* **Line 4:** seed, drive motor, sim time against the task's time limit, playback speed, and the status. Status is `running`, then `SUCCESS` (green) or `TIMEOUT` / `TIPPED` (red).
* **End:** the last frame is held for 2.5 s with a banner showing the result.
* **Playback speed** is chosen so a clip lasts about 10-28 s. Very short RL episodes play in slow motion (0.25x-0.75x) and 35-45 s scripted time-outs play at 1.5-2x. The sim time in line 4 always shows true sim time.
* **Green post:** the goal point (for every task except stuck wheel, which succeeds once all four wheels are back on the deck for 0.5 s).
* **Slope and side-slope clips:** in this sim an incline is made by **tilting gravity** over a flat floor. So the frame is rotated, by the angle given in the footer, until true "down" points down the screen. The ground then looks inclined, as it really is for the robot. The Yosemite clips use a real terrain heightfield, so they are not rotated.

## Files

| File | Task | This episode | Controller / policy | Policy md5 | Seed | Motor | Outcome (sim time) | Video length (playback) | Size |
|---|---|---|---|---|---|---|---|---|---|
| [stuck__scripted__seed10.mp4](stuck__scripted__seed10.mp4) | stuck wheel (30-60 mm hole) | rear-right wheel in a 59 mm pothole | scripted baseline (`tasks_env.Baseline`) | `-` | 10 | m555 | FAIL (time limit) at 45.00 s | 25.0 s (2x) | 3.3 MB |
| [stuck__rl_gpu__seed10.mp4](stuck__rl_gpu__seed10.mp4) | stuck wheel (30-60 mm hole) | rear-right wheel in a 59 mm pothole | `~/rl_runs/gpu/best_policy.npz` | `8134fa7c8db8` | 10 | m555 | SUCCESS at 3.30 s | 15.7 s (0.25x) | 3.0 MB |
| [ditch__scripted__seed2.mp4](ditch__scripted__seed2.mp4) | ditch crossing 80-250 mm | ditch 229 mm wide, 61 mm deep | scripted baseline (`tasks_env.Baseline`) | `-` | 2 | m555 | FAIL (time limit) at 40.00 s | 29.2 s (1.5x) | 3.1 MB |
| [ditch__rl_gpu__seed2.mp4](ditch__rl_gpu__seed2.mp4) | ditch crossing 80-250 mm | ditch 229 mm wide, 61 mm deep | `~/rl_runs/gpu/best_policy.npz` | `8134fa7c8db8` | 2 | m555 | SUCCESS at 6.70 s | 15.9 s (0.5x) | 2.4 MB |
| [steps__scripted__seed2.mp4](steps__scripted__seed2.mp4) | steps / rocks 20-60 mm | kerb 30 mm high | scripted baseline (`tasks_env.Baseline`) | `-` | 2 | m555 | FAIL (time limit) at 30.00 s | 22.5 s (1.5x) | 1.6 MB |
| [steps__rl_cpu__seed2.mp4](steps__rl_cpu__seed2.mp4) | steps / rocks 20-60 mm | kerb 30 mm high | `rl_runs/mt/best_policy.npz` | `61526fced82c` | 2 | m555 | SUCCESS at 8.05 s | 13.2 s (0.75x) | 3.7 MB |
| [side__scripted__seed7.mp4](side__scripted__seed7.mp4) | side slope 5-30 deg | 20.6 deg side slope | scripted baseline (`tasks_env.Baseline`) | `-` | 7 | m555 | FAIL (time limit) at 30.00 s | 22.5 s (1.5x) | 3.7 MB |
| [side__rl_cpu__seed7.mp4](side__rl_cpu__seed7.mp4) | side slope 5-30 deg | 20.6 deg side slope | `rl_runs/mt/best_policy.npz` | `61526fced82c` | 7 | m555 | SUCCESS at 9.50 s | 15.2 s (0.75x) | 2.9 MB |
| [slope__scripted__seed4.mp4](slope__scripted__seed4.mp4) | slope climb 3-25 deg | 23.7 deg uphill grade | scripted baseline (`tasks_env.Baseline`) | `-` | 4 | m555 | FAIL (time limit) at 35.00 s | 25.8 s (1.5x) | 7.4 MB |
| [slope__rl_cpu__seed4.mp4](slope__rl_cpu__seed4.mp4) | slope climb 3-25 deg | 23.7 deg uphill grade | `rl_runs/mt/best_policy.npz` | `61526fced82c` | 4 | m555 | SUCCESS at 25.50 s | 28.0 s (1x) | 2.0 MB |
| [steps_yosemite__scripted__seed3.mp4](steps_yosemite__scripted__seed3.mp4) | steps / rocks 20-60 mm - Yosemite terrain patch | Yosemite ground patch #26 (dirt_trail, 8.2 deg grade) | scripted baseline (`tasks_env.Baseline`) | `-` | 3 | m555 | SUCCESS at 20.30 s | 29.6 s (0.75x) | 1.9 MB |
| [steps_yosemite__rl_cpu__seed3.mp4](steps_yosemite__rl_cpu__seed3.mp4) | steps / rocks 20-60 mm - Yosemite terrain patch | Yosemite ground patch #26 (dirt_trail, 8.2 deg grade) | `rl_runs/mt/best_policy.npz` | `61526fced82c` | 3 | m555 | SUCCESS at 8.75 s | 14.2 s (0.75x) | 1.8 MB |
| [side_yosemite__scripted__seed4.mp4](side_yosemite__scripted__seed4.mp4) | side slope 5-30 deg - Yosemite terrain patch | Yosemite ground patch #62 (forest_duff, 19.6 deg grade) | scripted baseline (`tasks_env.Baseline`) | `-` | 4 | m555 | FAIL (time limit) at 30.00 s | 22.5 s (1.5x) | 1.8 MB |
| [side_yosemite__rl_cpu__seed4.mp4](side_yosemite__rl_cpu__seed4.mp4) | side slope 5-30 deg - Yosemite terrain patch | Yosemite ground patch #62 (forest_duff, 19.6 deg grade) | `rl_runs/mt/best_policy.npz` | `61526fced82c` | 4 | m555 | SUCCESS at 16.90 s | 25.0 s (0.75x) | 2.5 MB |
| [slope_yosemite__scripted__seed0.mp4](slope_yosemite__scripted__seed0.mp4) | slope climb 3-25 deg - Yosemite terrain patch | Yosemite ground patch #16 (sand_bank, 11.6 deg grade) | scripted baseline (`tasks_env.Baseline`) | `-` | 0 | m555 | SUCCESS at 10.95 s | 17.1 s (0.75x) | 2.2 MB |
| [slope_yosemite__rl_cpu__seed0.mp4](slope_yosemite__rl_cpu__seed0.mp4) | slope climb 3-25 deg - Yosemite terrain patch | Yosemite ground patch #16 (sand_bank, 11.6 deg grade) | `rl_runs/mt/best_policy.npz` | `61526fced82c` | 0 | m555 | SUCCESS at 13.70 s | 20.8 s (0.75x) | 2.3 MB |

Combined videos:
* `side_by_side__synthetic_tasks.mp4`: stuck wheel, ditch, steps, side slope, slope (synthetic terrain), each pair on one clock with a 2 s title card.
* `side_by_side__yosemite_patches.mp4`: steps / rough ground, side slope and slope on real Yosemite terrain patches.

## Which policy is shown where

| Policy | Trained on | md5 | Shown for |
|---|---|---|---|
| `~/rl_runs/gpu/best_policy.npz` (checkpoint of 04:06; `deploy_0445.npz` is a byte-identical copy, same md5) | MuJoCo **Warp** (GPU) trainer, tasks **stuck + ditch** only, 130 M steps; its own held-out eval in the GPU sim (200 episodes per task): stuck 0.995, ditch 0.945 | `8134fa7c8db8959576dc2b3f124350f1` | stuck, ditch |
| `rl_runs/mt/best_policy.npz` (04:15, the final best; the CPU run ended at 04:31 "budget reached") | CPU MuJoCo multi-task PPO (`ppo_mt.py`), trained on steps 50 %, side 30 %, slope 15 %, stuck 5 %; eval at update 1020 (8 episodes per task): steps 1.00, side 0.75, slope 0.62 against scripted 0.50 / 0.62 / 0.62 | `61526fced82c481cd952fd8baf45be1d` | steps, side, slope (synthetic and Yosemite) |

Both use observation contract v2 (`deployable-v1`): 160 observations, stacked as [obs_t, obs_t-1, a_t-1] = 334 inputs, giving 14 actions. That is exactly what `tasks_env.MultiTaskEnv` produces, so both run **unchanged** in the CPU MuJoCo env. The GPU policy was trained in MuJoCo Warp and is shown here in CPU MuJoCo, so its stuck and ditch clips double as a cross-simulator check. In this env it succeeded in 12 of 12 stuck seeds, 12 of 12 ditch seeds at 165 mm and 6 of 6 at 229 mm (see the next section).

**Not rendered: `~/rl_runs/slope/best_policy.npz` (md5 `065ad1ba…`).** This policy was trained by `fastsim/rl/ppo_masq.py` in the **lite** numpy sim (`rl_envs.SlopeClimbEnv`, not MuJoCo). Its contract is different: 22 observations ×2 + 3 = 47 inputs, and 3 outputs that form a body twist (vx, vy, wz), with no lift or width control. The MuJoCo env does not produce its 22-dim observation. Feeding it a hand-built imitation of that observation would not show what the trained policy actually does, so it was left out. The slope clips here use the CPU multi-task policy instead, which was trained on slope.

## How the seeds were picked (read this before drawing conclusions)

Every clip is a normal eval episode, set up exactly as in `final_eval_mt.py` (`MultiTaskEnv(n, seed, randomize=True, auto_reset=False, fixed=[task])`, eval difficulty d = 1). Before rendering, each task was run without graphics for seeds 0-11 (Yosemite and 229 mm ditch: seeds 0-7 / 0-5) with both controllers. All results are in [`seed_search.csv`](seed_search.csv).
**Where the two controllers differ, a seed was chosen that shows the difference** (usually scripted fails, RL succeeds). So the clips show what each controller can do. They are **not** a random sample. The success counts over all searched seeds are:

| Task (searched seeds) | Scripted success | RL success |
|---|---|---|
| stuck | 8/12 | 12/12 |
| ditch | 0/12 | 12/12 |
| ditch_229mm | 0/6 | 6/6 |
| steps | 1/12 | 6/12 |
| side | 8/12 | 9/12 |
| slope | 9/12 | 10/12 |
| steps_yosemite | 8/8 | 8/8 |
| side_yosemite | 4/8 | 5/8 |
| slope_yosemite | 3/8 | 3/8 |

Notes:
* `ditch` with one env always gets the middle width, 165 mm (the eval spreads widths over the env slots). The ditch clip uses env slot 3 of 4, giving a **229 mm wide** ditch, near the 250 mm top of the range.
* The RL steps policy fails on every kerb of 40 mm or more in the search (it succeeds on kerbs of 23-33 mm and on rocks). The steps clip shows a 30 mm kerb.
* Several Yosemite slope and side seeds end as **"tipped" at 0.05 s for both controllers**. The robot is flagged as tipped at the very first control step on steep granite or dirt patches, before any controller can act. This is a problem with how the env spawns the robot or with its tip check, not a controller failure, and it lowers both controllers' Yosemite slope and side scores in the eval. It was reported to the coordinator. The code was not changed.
* On the 23.7° slope (seed 4), the RL policy **drives diagonally across the slope** (it reaches y ≈ 2 m before turning back to the goal at y = 0) instead of straight up. Climbing diagonally lowers the effective grade. The scripted controller drives straight up the grade and reaches only x = 1.5 m of the 2.5 m before the 35 s limit. In the other scripted failures it is stopped at the obstacle: kerb at x = 0.44 m, ditch at x = 0.56 m.
* The scripted baseline reads the **true** robot pose from the simulator. The RL policy sees only the deployable sensors: IMU, wheel odometry, motor currents, lift and width positions, and a noisy, delayed elevation patch.
* Every rendered outcome matches the outcome of the same seed run without graphics. The CAD meshes have no mass and no collision, so the physics is identical.

## Reproduce

```
cd ~/swerve_metrics/fastsim/mujoco
# MUJOCO_GL=egl, renders offscreen; frames are piped to /usr/bin/python3 encode_frames_cv2.py (cv2 + FFMPEG, H.264)
~/.venvs/masq_rl/bin/python record_rl_videos.py search --task steps --ctrl ~/swerve_metrics/rl_runs/mt/best_policy.npz --seeds 0-11
~/.venvs/masq_rl/bin/python record_rl_videos.py render --task steps --seed 2 --ctrl baseline --expect_t 30 --out steps__scripted__seed2.mp4
~/.venvs/masq_rl/bin/python record_rl_videos.py render --task ditch --n 4 --idx 3 --seed 2 --ctrl ~/rl_runs/gpu/best_policy.npz --expect_t 6.7 --out ditch__rl_gpu__seed2.mp4
~/.venvs/masq_rl/bin/python record_rl_videos.py render --task side --seed 4 --yos --ctrl ... --out side_yosemite__rl_cpu__seed4.mp4
/usr/bin/python3 combine_side_by_side.py out.mp4 scripted.mp4 rl.mp4 [...]
```
Each clip has a `.json` file next to it with the full episode record: scenario, outcome, time, playback speed, frame count and policy md5.
Video settings: 960x540, 25 fps, H.264 (avc1). Rendering ran at nice 15, one sim thread per process, while the GPU trainer kept running.
