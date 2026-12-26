# Tilt limit = the robot's 28 deg

**Problem:** training failed an episode only at 35 deg of tilt, but the robot hands back control at 28 deg.

**Change:** `tasks_env.py` (diff in `tasks_env.diff`), off by default.
- `tilt_fail_deg=28` or `MASQ_TILT_FAIL_DEG=28`: the episode fails when |roll| or |pitch| passes 28 deg, each axis on its
  own, as in `rl_skill_runner.py`. A penalty grows from 0 at 20 deg to 0.01 per step at 28 deg.
- `tilt_redraw=True` or `MASQ_TILT_REDRAW=1`, training only: replaces Yosemite starts already past the limit and caps
  synthetic grades at 25 deg. In a check of 80 starts per task, 1 slope start was still past the limit.

**Check, option off:** observations, rewards and episode ends are bit-identical to the original on all 5 tasks
(6 episodes x 150 steps each).

**Result:** n = 100 per cell, seed 777, 95 % Wilson intervals.

| Task | Controller | off (35 deg) | on (28 deg) | episodes past 28 deg, off | stopped at 28 deg, on | already past 28 deg at the start |
|---|---|---|---|---|---|---|
| stuck | scripted | 62% [52, 71] | 62% [52, 71] | 1% | 1% | 0% |
| stuck | mt | 4% [2, 10] | 4% [2, 10] | 2% | 0% | 0% |
| stuck | mt_fixtip | 1% [0, 5] | 1% [0, 5] | 1% | 0% | 0% |
| ditch | scripted | 0% [0, 4] | 0% [0, 4] | 1% | 1% | 0% |
| ditch | mt | 1% [0, 5] | 1% [0, 5] | 11% | 11% | 0% |
| ditch | mt_fixtip | 0% [0, 4] | 0% [0, 4] | 11% | 11% | 0% |
| slope | scripted | 55% [45, 64] | 55% [45, 64] | 6% | 5% | 3% |
| slope | mt | 46% [37, 56] | 45% [36, 55] | 27% | 26% | 3% |
| slope | mt_fixtip | 42% [33, 52] | 41% [32, 51] | 18% | 18% | 3% |
| side | scripted | 77% [68, 84] | 66% [56, 75] | 21% | 21% | 19% |
| side | mt | 50% [40, 60] | 44% [35, 54] | 48% | 48% | 19% |
| side | mt_fixtip | 52% [42, 62] | 45% [36, 55] | 43% | 42% | 19% |
| steps | scripted | 55% [45, 64] | 55% [45, 64] | 1% | 1% | 0% |
| steps | mt | 73% [64, 81] | 73% [64, 81] | 2% | 1% | 0% |
| steps | mt_fixtip | 73% [64, 81] | 72% [63, 80] | 2% | 2% | 0% |

- The limit matters on side slopes: every controller loses 6 to 11 points there. Elsewhere the change is at most 1 point.
- 19 % of the side-slope scenarios start past 28 deg, so no controller can pass them with the limit on.
- On side slopes the RL policies pass 28 deg in 43 to 48 % of episodes, the scripted controller in 21 %.

**Training:** `mt_tilt28` (8 h, 90 million steps, seed 1, option and redraw on), finished 26 Dec. Policy: `mt_tilt28_policy.npz`; full numbers: `mt_tilt28_eval_777.json`.
Success with the 28 deg limit, 100 per task, seed 777:

| Task | Scripted | `mt` | `mt_tilt28` |
|---|---|---|---|
| stuck | 62 | 4 | 53 |
| ditch | 0 | 1 | 1 |
| slope | 55 | 45 | 53 |
| side | 66 | 44 | 73 |
| steps | 55 | 73 | 79 |
| average | 48 | 33 | 52 |

It tips more than the scripted controller on ditches (25 % against 1 %) and slopes (21 % against 6 %). 
**Second seed** (`mt_tilt28_s2`, same settings, resumed after laptop sleep and a restart, 10 h of clock time, 84 million steps), same test: stuck 17, ditch 8, slope 62, side 68,
steps 82, average 47. Only the gain on steps (79 and 82 against 55) holds up across both seeds. The stuck score of seed 1 (53) does not.
