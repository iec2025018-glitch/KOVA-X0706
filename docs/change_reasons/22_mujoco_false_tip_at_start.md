# 22 — MuJoCo fast sim: false "tipped at t = 0.05 s" on Yosemite patches (spawn fix)

**When:** 25 Dec 2026, 04:51–06:30 (installed 05:01). **File:** `~/swerve_metrics/fastsim/mujoco/tasks_env.py`
(`MultiTaskEnv._reset`, new `_place_on_terrain`, `_start_ok`, `_yos_h`; `_setup_yos` takes an optional `pick`).
**Backup:** `~/swerve_metrics/masqiller_tests/results/tasks_env.py.pre_falsetip` (md5 9a69af19…, mtime 25 Dec 00:03).
**Test:** `~/swerve_metrics/fastsim/mujoco/test_yos_spawn.py` (10/10 PASS). **Numbers:** `~/swerve_metrics/fastsim/rl/falsetip_fix_20261225.md`.

## Symptom

The video helper (`record_rl_videos.py search … --yos`) showed episodes on real Yosemite ground patches that ended as
"tipped" at **t = 0.05 s**, the first tip check, for the scripted controller **and** the RL policy on the same seeds
(`recordings/rl_mujoco/seed_search.csv`: slope seeds 2, 4, 6, 7; side seeds 0, 1). A controller cannot tip a robot in
one 50 ms control step, and two different controllers failing on identical seeds means the cause is in the env.

How big it was. In the video-helper episodes, seeds 0–99 with the scripted controller, the robot was already tipped by
t = 0.1 s on **46 of 100 slope-patch starts, 11 of 100 side-patch starts and 1 of 100 rough-ground (steps) starts**. In
the held-out final eval that finished at 04:58 (`fastsim/rl/mt_final_episodes.csv`, code 357e1a14ae), the robot was
tipped at t ≤ 0.1 s on **60 of 100** Yosemite slope episodes, **17 of 100** Yosemite side episodes and **3 of 100**
Yosemite steps episodes, for both the baseline and the PPO policy. Those episodes count as failures in `succ_slope_yos`
/ `succ_side_yos`.

## Root cause

**The spawn pose did not match the terrain.** The old `_reset` placed the robot **level** (yaw only), with its lowest
wheel at `max(terrain height on a 3 × 3 grid ±0.35 m around the spawn point) + 1 cm` (+2 mm in `MasqMJ.reset`). Then
it ran the 1.0 s braked settle in `MasqMJ.reset`, and only then started the clock (t = 0). On a sloped patch the uphill
grid point sets the height, so the downhill wheels hung far above the ground. The robot fell onto its uphill wheels,
pitched, and on the steeper patches tumbled over **during the settle, before the controller ever ran**. At t = 0 it was
already upside down or on its side, and the first `step()` tip check (tilt > 35°) fired correctly.

Proof (numbers in the results file):

- **Wheel gap at spawn** (pre-settle, wheel bottom minus the patch under that wheel, old code): on the 46 false-tipped
  slope starts the largest gap was **0.14–0.35 m (median 0.23 m)**. On the 54 slope starts that survived it was median
  0.08 m. Side starts: tipped 0.26–0.47 m (median 0.36 m) against median 0.16 m. The **smallest** gap over all 300
  starts was +13 mm, so no wheel started inside the ground: **this is not a penetration problem.**
- **The terrain plane under the four wheels** was 13.5–26.9° (median 21°) on the tipped slope starts, but the body was
  spawned at 0°.
- **The settle trace** (slope seed 4, patch #54): free fall for 0.15 s (vz −1.1 m/s), first contact, then pitch goes
  −7.6° → −30° → −62° → −88° and roll goes to 150–180° by t = 0.7 s of the settle. The episode then "starts" at
  pitch −88°.
- **The tip check is not the problem.** It fires on robots that really are past 35° (old t = 0 tilt 90–160°). A grace
  period would only have hidden robots that are lying on their backs.
- **The heightfield sampling is not the problem.** MuJoCo `mj_ray` against the patch hfield and `tasks_env.heights()`
  agree within 0.0 mm median and 2.9 mm max over 822 points on 5 patches. The spawn used the right heights; it just
  used them for a level body.

A second, smaller cause appeared once the pose was fixed. On 6 of the 300 starts (5 slope, 1 side), the robot, placed
correctly on the terrain plane, **still** tumbles during the braked settle. These spots are 26–33° under the wheels,
e.g. a 'side' patch that, turned 90°, is 33° **nose-down** at the start point, where the 0.28 m wheelbase tips forward.
The patch is chosen by its mean grade (`grade_x_deg`), but the local ground at x = −0.8 m can be much steeper. Nobody
would start a run with the robot parked there. This is scenario generation, not a controller result.

## What was changed

All in `tasks_env.py`; only Yosemite-patch episodes are affected.

1. **Terrain-normal spawn** (`_place_on_terrain`). Reset Yosemite envs with `settle=0`. Fit a least-squares plane
   to the patch heights at 9 points around each of the 4 wheels and tilt the body onto that plane, keeping the drawn
   heading. Lower it until the lowest wheel bottom (along the normal) is 2 mm above the ground, the same clearance as
   the flat spawn. Then use MuJoCo's own collision: while any contact has dist < −0.1 mm, raise the body by that
   depth + 2 mm (≤ 10 iterations). Then run the **same 1.0 s braked settle** as `MasqMJ.reset` (wheel frictionloss
   2.0). If the body still rotates faster than 0.3 rad/s, settle up to 1 s more in 0.25 s steps.
2. **Start feasibility check** (`_start_ok`). The settled, braked robot must pass the same test `step()` uses
   (tilt ≤ 35°, body not 0.15 m below the ground, finite state, inside ±3.8 m), and the body must not be rotating
   (< 0.3 rad/s). Sliding is allowed. If it fails, the episode takes the **next candidate** of the same
   nearest-grade list (`_setup_yos(pick=…)`: same 6 patches × same allowed rotations, in order). No random numbers are
   drawn, and the grip factor of the first draw is kept, so every later episode in the stream is unchanged.
   `env.spawn_diag[i]` records the plane tilt, penetration, rejected (patch, rotation, tilt) and `start_ok`;
   `env.n_redraw` counts re-draws.
3. `heights()` now calls the new per-env `_yos_h` (same bilinear formula, refactored so the spawn can use it).

Not changed: the tip criterion, the step-time logic, flat / tilted-gravity / box terrain (bit-identical, tested), the
episode random stream, observation/action contract, rewards.

## Why this way (alternatives rejected)

- **Tip-check grace period (e.g. ignore tips for the first 0.5–1 s):** rejected. The check was right: the robots
  really were upside down at t = 0. A grace period would let a robot lying on its back "start" the episode, and it
  would also hide real early tips, which must still count (tested).
- **Spawn higher / lower, or a bigger settle:** does not help. The problem is the body angle, not the height. A
  longer settle just gives the tumble more time.
- **Spawn on the terrain normal only (step 1 without step 2):** this fixed 52 of the 58 affected starts. The remaining
  6 (plus one start that ended the settle mid-tumble at 33° and tipped at 0.05 s, slope seed 38) are spots where the
  braked robot cannot stand. Counting those as controller failures would keep an env artefact in the score.
- **Reject starts on a pre-computed slope threshold (e.g. plane tilt > 25°):** rejected. It would remove many steep
  but feasible starts (survivors had plane tilts up to 33°) and bias the eval toward easy ground. Using the physics
  rejects only spots where the parked robot really falls.
- **First rest check (also |v| < 0.1 m/s):** tried, then dropped. It rejected 41 starts, mostly robots creeping down
  steep low-grip patches with brakes on. That is a real, hard start the controller must handle, and rejecting it would
  bias the eval toward easy ground. The final check rejects only rotation (a tumble), which leaves 6 re-draws in 300.
- **Re-draw with fresh random numbers:** rejected. It would shift the random stream for every later episode in the
  env and make the before/after comparison and the GPU sampler less reproducible.

## Evidence

- `test_yos_spawn.py` 10/10 PASS (25 Dec ~05:06). Checked: all 58 previously false-tipped (task, seed) starts are
  upright (< 35°) and not tipped at t = 0.05 / 0.1 s. A robot turned upside down after reset is counted tipped at the
  first step (t = 0.05 s, no grace). Roll-kicked robots (8 rad/s at t = 0) are counted tipped at t = 0.20 s on side,
  slope and steps patches. Flat / tilted / box episodes (slope, side, steps, stuck, ditch) are bit-identical to the
  pre-fix env: same draws and rng state, same qpos after reset and after 1 s.
- 300-start scan after the fix: **0** starts tipped by t = 0.1 s (before: 58). Largest tilt at t = 0 is 34.5°.
  6 re-draws, 7 extra settles.
- Before/after success, Yosemite-patch episodes (full tables in `fastsim/rl/falsetip_fix_20261225.md`). After the
  fix, no episode tipped at t ≤ 0.1 s in any run.
  - Final-eval layout (n = 200 per task, seed 4242, 100 Yosemite slots each), old → fixed env: slope scripted
    29 → 51 %, PPO 23 → 29 %; side scripted 61 → 75 %, PPO 51 → 50 %; steps 89 → 91 % and 88 → 90 %.
  - Video-helper seeds 0–99: slope scripted 42 → 64 %, RL CPU 39 → 50 %, RL GPU 29 → 33 %; side 61 → 68 %,
    61 → 59 %, 12 → 13 %; steps 94 → 94 %, 94 → 95 %.
  - The GPU policy was trained on stuck + ditch only, so its numbers here are out of distribution.
  - **Takeaway:** the false tips hid part of the RL-vs-scripted gap on Yosemite patches. RL now tips for real on
    many of the starts that used to be instant tips.

## Side effects / risks

- **Earlier Yosemite numbers are not comparable.** Any `succ_*_yos` from before 05:01 25 Dec, including the final eval
  `mt_final_episodes.csv` / `mt_final_summary.json` (code 357e1a14ae) and the video seed search, counted 46–60 % of
  slope-patch and 11–17 % of side-patch episodes as instant tips. Overall `succ_slope` / `succ_side` were lowered too
  (half the eval episodes are on patches). The synthetic (`*_flat`) numbers are unchanged. The `code` hash in the
  final-eval CSV changes, so new rows can be told apart.
- **Harder scored episodes.** Starts that used to end at 0.05 s now run to the end. Many steep slope patches end in
  **time-out** (the robot holds but cannot climb), so success rises less than the false-tip count fell. That is the
  real difficulty, now visible.
- **6 of 300 starts (2 %) use a neighbouring patch.** The eval distribution moves slightly away from the steepest
  spots: spots where a parked robot falls over. They are logged in `spawn_diag`.
- **Training.** Processes already running (final eval workers, GPU trainer) kept the old module. Any **new** CPU
  training run (`ppo_mt.py`) gets the fixed starts: steep patches stop giving free −10 tip penalties at t = 0, so its
  reward curve is not comparable with runs before 05:01.
- **Residual env edge case (found, not fixed).** Side seed 15 (patch #74) slides 0.65 m during the braked settle
  and starts 4 mm above the step() "fall" line (z < −0.45 m where the patch is below −0.3 m). All three controllers
  are flagged at 0.15 s. Root: patches that drop below −0.5 m inside the 6 × 6 m area are replaced there by the
  `under` catch plane, and `heights()` clamps at −0.5. Follow-up: lower the catch plane / clamp below each patch's
  minimum, or require starts ≥ 5 cm inside the fall limit. Not done, so this change stays minimal and the
  re-measure stays consistent.
- **Reset cost.** Not timed on its own. The 300-start scan took 31 s both before and after the fix. Up to 1 s extra
  settle on ~2 % of starts.
- **GPU env** (`fastsim/gpu_rl/gpu_env.py`, not edited). It has the same tip test (line 504) and the same 1 s braked
  settle on the GPU, but it trains only stuck + ditch. Its model removes the Yosemite hfield (`gpu_model.py`), so it has
  no Yosemite spawns and no false tips. `CpuScenarios` forces `settle=0` by wrapping `s.reset`. If Yosemite tasks are
  ever ported to the GPU env, note that `_place_on_terrain` runs its own CPU settle (not through `s.reset`) and the
  GPU would need the hfield and its own post-settle check.

## Rollback

```bash
D=~/swerve_metrics/fastsim/mujoco
cp ~/swerve_metrics/masqiller_tests/results/tasks_env.py.pre_falsetip $D/.tasks_env.py.tmp && \
  chmod --reference=$D/tasks_env.py $D/.tasks_env.py.tmp && mv $D/.tasks_env.py.tmp $D/tasks_env.py
```
Remove `test_yos_spawn.py` too, or it will fail against the old env. No other file depends on the new attributes.

## Status

Live since 25 Dec 05:01 (new processes only). `test_yos_spawn.py` 10/10 PASS. Before/after re-measured 05:01–05:58
(results file). Recommended: quote Yosemite numbers from the fixed-env final-eval layout (results file, section 2),
not from `mt_final_summary.json` of 04:58. Open: the catch-plane / fall-line edge case above.
