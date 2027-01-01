# Partner to-do list: masqiller RL and analysis

**Owner of the RL work from 25 Dec 2026: you.** The full Gazebo/ROS sim runs only on the other laptop. You work in
MuJoCo, which runs on your laptop with no ROS, no Gazebo and no GPU. There is no robot hardware at home, so there are
no bench tests for now.

Read first:
- `partner/PARTNER_TONIGHT_3H.pdf`: tonight's 3-hour plan (start here).
- `docs/FINAL_REPORT_20261225.md`: what exists, the results, and what is open (section 6).
- `partner/partner_kit_20261225.zip`: your MuJoCo kit. Its `README_PARTNER.md` has setup and commands.

## How to work and hand back

1. Clone this repo. Unzip the kit outside the repo folder.
2. One branch per piece of work: `partner/<topic>`, for example `partner/tilt28`.
3. Put results and notes under `partner_work/<topic>/` in your branch (never inside `partner/`: the main laptop overwrites that folder on every sync):
   - the eval's `mt_final_summary.json`;
   - a short `NOTES.md`: what you changed, why, numbers before and after.
4. Code changes to the kit go in `partner_work/<topic>/`: the changed files plus a `.diff` against the kit copy.
5. Keep `partner_work/STATUS.md` up to date: one line per item (status, branch, result).
6. Open a pull request. The sim owner reviews it, then runs it in the full Yosemite sim.
7. Use only this repo (KOVA-X0706). Never push to `main`.
8. Never change the four trained policies in `rl_runs/`. Save new ones under a new name.

## Setup (15 min)

1. Install Python 3.10+, then: `pip install mujoco numpy`. Add `torch` (the CPU build) for training.
2. Unzip the kit and run the smoke test from its README (`run.sh eval rl_runs/mt/best_policy.npz 4 1`, or
   `RUN_EVAL.bat` on Windows). It should end by printing a small JSON summary.
3. Training needs at least 40 GB free disk. Keep the laptop plugged in and awake.

## A. RL work, in this order

Each item gives the change, the check, and the time it takes.

1. **Tilt limit = the robot's** (2 h code + 1 h eval).
   - Mismatch: training counts a tip-over at 35°, but on the robot RL aborts at 28° (`max_tilt_deg` in
     `ros2_ws/src/masqiller_reconfig/scripts/rl_skill_runner.py`). In Yosemite, the retrained policy aborted at 28°.
   - Change: in `fastsim/mujoco/tasks_env.py`, end the episode as failed above 28° and add a small penalty from 20°.
     Put it behind an option, so the old evals stay comparable.
   - Check: re-evaluate the 4 policies and report the share of episodes that pass 28°.
2. **Check how far the kerb curriculum went** (15 min).
   - `fastsim/rl/<run>/mt_train.csv` logs the curriculum level per task.
   - The report says kerbs were trained up to 30 mm; the env allows 60 mm (`h = 0.02 + 0.04 * hard` in `_setup_steps`).
   - Find which is true for each policy.
3. **One success test everywhere** (3 h).
   - Mismatch: the GPU env's stuck-wheel success needs the wheel freed for 0.5 s (`hold_steps` in
     `fastsim/gpu_rl/gpu_env.py`); the robot's test (`MTObsV2.outcome` in `rl_skill_core.py`) does not.
   - Change: write one plain-Python outcome function per task.
   - Check: a test proving it agrees with both envs' rules on the same recorded episodes.
4. **Robot-like delays** (2 h code + evals).
   - Mismatch: the env delays actions 0–100 ms; the robot's driver has a 0.2 s watchdog that fired 1–5 times per
     Yosemite run.
   - Change: widen the delay to 0–200 ms and sometimes repeat the last action for 1–4 steps (5 % chance).
   - Check: first measure how much the current policies drop; then train with it.
5. **Several kerbs per episode** (3 h code).
   - Yosemite has 40, 60 and 80 mm kerbs in a row; the env has one per episode.
   - Change: add a `steps_seq` layout with 2–3 kerbs 0.6–1.0 m apart, success past the last one.
6. **Is 80 mm climbable at all?** (2 h)
   - Run the scripted controller on kerbs of 60–80 mm (copy `tasks_env.py`, change the height range).
   - If nothing ever climbs 80 mm, RL training for 80 mm is pointless. Say so and stop there.
   - New 25 Dec (corrected 20:55): in the full Gazebo sim (Yosemite steps section, kerbs 40/60/80 mm) the scripted
     controller (3 of 3) and the retrained policy `mt_fixtip` (2 of 2) stop at the 40 mm kerb, while the OLDER policy
     `rl_runs/mt` ~~climbed 40 and 60 mm in 4 of 4 runs (once onto 80 mm). So 40 mm is climbable; the retrain lost the~~ **[corrected 1 Jan: withdrawn; the pass rule let the rover drive round the kerbs, so this does not show 40 mm is climbable]**
     skill. Compare mt vs mt_fixtip on 40/50/60 mm kerbs in MuJoCo (n = 200) and find what changed in the retrain.
7. **Training runs** (overnight each; start one at a time):
   - a. `run.sh train mt_seed1 8 1`: second training seed of the multi-task policy (paper: is it luck?).
   - b. The same with items 1 + 4 switched on (`mt_tilt28`): the version meant for the robot.
   - c. Ablation, no reconfiguration: lift held at 40 mm and width at nominal (`mt_noreconf`). This tests the
     paper's main claim that width + lift help.
   - d. Kerbs only (`fixed=['steps']`) for 4 h vs the multi-task policy.
   - After each run: `run.sh eval rl_runs/<name>/best_policy.npz 200 777` and `... 200 1234`.
   - Report success ± spread per task.
8. **Failure analysis** (2–3 h, spreadsheet).
   - Each eval writes `mt_final_episodes.csv`. Make pivot tables of success by task × motor, slope grade, ditch
     width and kerb height.
   - Write down where each policy fails. This picks the next training target.

9. **Kerb skill: start states and rear-first climbing** (new 25 Dec 18:47, from `docs/change_reasons/39_rl_yaw_bridge.md`).
   - Found: the kerb policy always turns about 180° in 2.5–3 s and climbs rear-first, in MuJoCo and in Gazebo. The
     steps reward is only `-2*dist` plus the goal line (`tasks_env.py:440-446`), so rear-first costs nothing.
   - Found: steps episodes start only at rest, 0.45–0.7 m before the kerb (`tasks_env.py:408-418`). In Gazebo the
     skill is also called with the front axle already wedged at the kerb, and there it times out (2.5 cm/s for 25 s).
   - a. Add start states at the kerb: front wheels touching or on the kerb edge, speed 0–0.2 m/s (20 % of episodes).
     Eval: success from those starts, n = 200, before vs after.
   - b. Optional: a small heading term (e.g. `-0.1*(1-cos(yaw_rel))`) so it climbs front-first. Report success and
     time to cross with and without it. Front-first matters on the robot: the depth camera faces forward.

The GPU trainer (MJX) needs the other laptop's GPU. If a change should go into GPU training, describe it in your
pull request and the sim owner will run it.

## B. Other work (no sim)

1. **Motor datasheets** (2–3 h).
   - Find 2–3 sources for a GM37-555 12 V 1:19 (about 250 rpm, with encoder): no-load rpm and current, rated torque
     and current, stall torque and current, gearbox limit, encoder PPR.
   - Compare them with the sim's guesses: 7.0 A peak, 3.5 A continuous, 1.41 Ω, 15 kg·cm, firmware limit 6.5 A.
   - Write a table of the values, each source, and the spread.
2. **Compile the firmware** (2–3 h). Use VS Code + PlatformIO on:
   - `ros2_ws/src/masqiller_hardware/firmware/teensy_drive`
   - `.../masqiller_teensy`
   - `.../motor_board` (Arduino)

   Log every error with its file and line. Check the encoder counts: 11 PPR × 4 × 19 = 836, if the datasheet says 11 PPR.
3. **Battery datasheet** (1 h).
   - The sim assumes a 3S 5000 mAh pack, at least 20C, with a 30 A fuse.
   - Find your pack's real numbers and flag any mismatch.
4. **Check the sim's assumed numbers** against datasheets and literature, citing each source. The files are in
   `ros2_ws/src/swerve_sim_env/config/masqiller_models/`:
   - `timing_model.yaml`: RPLIDAR A1 and RealSense D435i;
   - `sensor_noise.yaml`;
   - `grip_presets.yaml`: friction per surface.
5. **Watch the recordings and log failures** (2 h).
   - Files: `recordings/sims/Y2b_meadow_grass_v9_rear_colour.mp4` (the pauses at the grass turn-round) and
     `recordings/yosemite_rl/steps_*`.
   - One row per event: video, mm:ss, what happened, what was in view.
6. **Paper** (ongoing).
   - Figures:
     - pothole success vs depth, with 95 % error bars;
     - kerb success in MuJoCo vs Yosemite;
     - climb ladder per motor.
   - Draft the Method and Results sections from the final report.
   - Collect 10–15 related papers with one line each.
7. **Reproducibility check** (2 h). Follow the README and report section 7 as a reviewer would, and list every step
   that is unclear or fails.
8. **Bench-test checklists for when you are back** (1–2 h). One page each for the 555 motor (no-load, stall, 25°
   hold, heat at 3 A for 5 min), the gearbox back-drive and the battery, plus the equipment needed.

## C. Your own upgrades

You are expected to find improvements yourself, not only to do this list. Good places to look:

- reward terms in `tasks_env.py`;
- PPO settings in `ppo_mt.py`;
- new task layouts;
- eval metrics that the paper needs.

For each idea, open a pull request whose `NOTES.md` covers:

1. **Problem:** what is wrong or missing, with a number.
2. **Change:** files and functions.
3. **Evidence:** before / after on seeds 777 and 1234, n = 200.
4. **Cost:** CPU hours and any risk.

Keep ideas small and measurable. One change per branch, so each can be judged on its own.

## Progress table (update it in your pull requests)

| Item | Status | Branch | Result |
|---|---|---|---|
| A1 tilt 28° | not started | | |
| A2 curriculum check | not started | | |
| A3 one success test | not started | | |
| A4 delays | not started | | |
| A5 kerb sequence | not started | | |
| A6 80 mm feasibility | not started | | |
| A7 training runs | not started | | |
| A8 failure analysis | not started | | |
| B1–B8 | not started | | |
