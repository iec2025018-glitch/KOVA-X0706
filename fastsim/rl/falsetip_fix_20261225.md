# False "tipped at t = 0.05 s" on Yosemite patches: fix and re-measure (25 Dec 2026)

Generated 25 Dec 2026 05:56. Change record: `~/swerve_metrics/change_reasons/22_mujoco_false_tip_at_start.md`.
Raw data and scripts are in `~/swerve_metrics/fastsim/rl/falsetip_fix_20261225/`.

## TL;DR

- **Cause.** The Yosemite-patch spawn put the robot body **level**, with its lowest wheel 1 cm above the highest
  terrain point within ±0.35 m. On sloped patches the downhill wheels hung **0.14–0.35 m** above the ground. During the
  1 s braked pre-episode settle the robot dropped, pitched and tumbled, so it began the episode on its back. The tip
  check at the first step (t = 0.05 s) was correct. It was not penetration, not a too-early tip check, and not
  heightfield sampling (MuJoCo hfield and `heights()` agree within 2.9 mm).
- **Fix.** The spawn is now tilted onto the terrain plane under the 4 wheels, starts with no penetration (checked with
  MuJoCo collision) and uses the same 1 s braked settle. If the parked, braked robot still fails the tip test
  (2 % of starts: 26–33° spots where it cannot stand), the next candidate patch is used. No random numbers are drawn
  for that, and the tip check itself is unchanged.
- **Size.** Old spawn, seeds 0–99: **46 %** of slope-patch, **11 %** of side-patch and **1 %** of steps-patch starts
  were tipped by t = 0.1 s, for every controller. In the 04:58 final eval: **60 % / 17 % / 3 %**. After the fix: **0**.
- **Real tips still count.** Tests: robot upside down → tipped at the first step; robot kicked into a roll → tipped
  at 0.20 s.
- **Effect on the scores.** The scripted controller gains most, because its former false-tip episodes become successes
  or time-outs. The RL policies gain less, because on many of those starts they now tip *for real*, later in the
  episode. **The gap between RL and scripted on Yosemite patches gets wider, not narrower.**
  - Final-eval layout, Yosemite slots: slope scripted 29 → **51 %**, PPO 23 → **29 %**; side scripted 61 → **75 %**,
    PPO 51 → **50 %**.
  - 100-seed helper set: slope 42 → **64 %** vs RL CPU 39 → **50 %**; side 61 → **68 %** vs 61 → **59 %**.
  - Steps patches barely change: 94 → 94 % scripted, 94 → 95 % RL CPU.
  - Many former false tips on slope patches become **35 s time-outs**: the robot holds but cannot climb the patch.

## 1. Re-measure: before / after, 100 seeds per task

Episode convention = the video helper (`record_rl_videos.run`). For seed s: `MultiTaskEnv(2, seed=s, randomize=True,
motors 555-weighted, auto_reset=False, fixed=[task])`, `reset(seed=s)`, env slot 1 is the Yosemite patch. Seeds 0–99,
the same list for every controller and for both env versions. Run at nice 15, 2 processes. BEFORE = the pre-fix
`tasks_env.py` (backup `.pre_falsetip`), AFTER = the fixed one. Controllers: scripted = `tasks_env.Baseline`;
RL CPU = `~/swerve_metrics/rl_runs/mt/best_policy.npz`; RL GPU = `~/rl_runs/gpu/best_policy.npz`. The GPU policy's
contract fits (contract 2, obs 160, act 14, same frame stack), but it was **trained on stuck + ditch only**, so its
slope / side / steps numbers are out of distribution. "Starts re-drawn" = episodes whose first-choice patch spot
failed the parked-robot check and took the next candidate.

| task | controller | n | BEFORE success | tipped (of which at t ≤ 0.1 s) | timeout | AFTER success | tipped (t ≤ 0.1 s) | timeout | starts re-drawn | Δ success |
|---|---|---|---|---|---|---|---|---|---|---|
| slope | scripted | 100 | 42 % | 47 (46) | 11 | 64 % | 1 (0) | 35 | 5 | +22 pp |
| slope | RL CPU best | 100 | 39 % | 48 (46) | 13 | 50 % | 18 (0) | 32 | 5 | +11 pp |
| slope | RL GPU best | 100 | 29 % | 51 (46) | 20 | 33 % | 36 (0) | 31 | 5 | +4 pp |
| side | scripted | 100 | 61 % | 18 (11) | 21 | 68 % | 7 (0) | 25 | 1 | +7 pp |
| side | RL CPU best | 100 | 61 % | 33 (11) | 6 | 59 % | 32 (0) | 9 | 1 | -2 pp |
| side | RL GPU best | 100 | 12 % | 49 (11) | 39 | 13 % | 47 (0) | 40 | 1 | +1 pp |
| steps | scripted | 100 | 94 % | 1 (1) | 5 | 94 % | 0 (0) | 6 | 0 | +0 pp |
| steps | RL CPU best | 100 | 94 % | 1 (1) | 5 | 95 % | 0 (0) | 5 | 0 | +1 pp |


How to read it. Most former false tips on slope patches become **time-outs**, not successes: the robot holds on the
steep patch but cannot climb it in 35 s. That is the real difficulty those episodes always had; the old spawn hid it
behind an instant "tip". Tips that remain all happen after t = 0.1 s. They are behaviour and still count. Check of
the after-fix tips within the first second:

- side seeds 30 and 54: the scripted controller succeeds and RL CPU tips at 1.0 s, so this is controller behaviour.
- side seed 15 (patch #74): all three controllers tip at 0.15 s. This is an env residual; see section 5.
- side seed 1 and slope seed 27 (both on patch #21, granite, 35° under the wheels at the spawn): all controllers tip
  at 0.7–1.35 s. This is real physics after t = 0 on a near-limit spot. It is counted, but it is a candidate for the
  section 5 follow-up.

Steps with the GPU policy was not run, to keep within the deadline. It is out of distribution anyway.

## 2. The 04:58 held-out final eval layout (n = 200 per task, seed 4242, odd slots on Yosemite), Yosemite slots only

Left: `fastsim/rl/mt_final_episodes.csv` (old env, code 357e1a14ae). Right: the same `final_eval_mt.job` re-run with
the fixed env (`falsetip_fix_20261225/final_layout_new*.csv`). PPO = the CPU best policy. The synthetic (non-Yosemite)
slots are bit-identical by test, so they were not re-run; their numbers in `mt_final_summary.json` stand.

| task (Yosemite slots) | controller | n | final eval 04:58 (old env): success | tipped (t ≤ 0.1 s) | timeout | fixed env: success | tipped (t ≤ 0.1 s) | timeout | Δ |
|---|---|---|---|---|---|---|---|---|---|
| slope | scripted | 100 | 29 % | 60 (60) | 11 | 51 % | 1 (0) | 48 | +22 pp |
| slope | PPO (CPU best) | 100 | 23 % | 62 (60) | 15 | 29 % | 22 (0) | 49 | +6 pp |
| side | scripted | 100 | 61 % | 24 (17) | 15 | 75 % | 9 (0) | 16 | +14 pp |
| side | PPO (CPU best) | 100 | 51 % | 45 (17) | 4 | 50 % | 43 (0) | 7 | -1 pp |
| steps | scripted | 100 | 89 % | 3 (3) | 8 | 91 % | 1 (0) | 8 | +2 pp |
| steps | PPO (CPU best) | 100 | 88 % | 5 (3) | 7 | 90 % | 3 (0) | 7 | +2 pp |


## 3. Reproduction: affected starts, roll / pitch / z at t = 0 … 0.1 s

The 58 (task, seed) starts tipped by t = 0.1 s with the old env. Scripted controller; the start is the same for every
controller. Roll and pitch are against gravity (deg) and z is the body z (m). "Max wheel gap" = the highest wheel
bottom above the patch under it, at the old spawn before the settle. The last column is the fixed env: the patch used
(re-drawn ones marked), tilt at t = 0 / 0.1 s, and whether it tipped by 0.1 s.

| task | seed | patch (class, grade) | old: max wheel gap at spawn, m | old roll / pitch / z at t = 0 | t = 0.05 | t = 0.1 | new: patch, tilt at t = 0 / 0.1, tipped |
|---|---|---|---|---|---|---|---|
| slope | 2 | #51 (dirt_trail, 6.3°) | 0.222 | 170° / -30° / 0.010 | 172° / -24° / 0.009 | 175° / -19° / -0.001 | #51, 24.2° / 24.2°, no |
| slope | 4 | #54 (forest_duff, 16.6°) | 0.216 | 68° / -88° / -0.282 | 74° / -89° / -0.287 | 179° / -89° / -0.290 | #54, 26.2° / 26.3°, no |
| slope | 6 | #31 (dirt_trail, 12.4°) | 0.137 | -174° / -72° / -0.006 | -173° / -72° / -0.011 | -171° / -74° / -0.034 | #31, 17.8° / 17.9°, no |
| slope | 7 | #73 (granite, 25.0°) | 0.242 | 155° / -85° / -0.234 | 154° / -85° / -0.234 | 159° / -84° / -0.234 | #73, 28.6° / 28.8°, no |
| slope | 8 | #55 (dry_meadow, 17.0°) | 0.264 | 1° / -90° / -0.293 | 2° / -90° / -0.293 | -179° / -90° / -0.292 | #55, 32.3° / 31.9°, no |
| slope | 9 | #38 (sand_bank, 20.2°) | 0.248 | 176° / -65° / -0.121 | 179° / -69° / -0.147 | 178° / -75° / -0.186 | #38, 22.7° / 22.5°, no |
| slope | 10 | #15 (granite, 23.3°) | 0.319 | 164° / -50° / -0.026 | 164° / -50° / -0.028 | 163° / -52° / -0.034 | #15, 28.0° / 27.9°, no |
| slope | 11 | #46 (sand_bank, 13.6°) | 0.148 | 69° / -86° / -0.048 | 162° / -79° / -0.041 | 167° / -71° / -0.025 | #46, 17.0° / 17.1°, no |
| slope | 12 | #51 (dirt_trail, 6.3°) | 0.229 | 172° / -25° / 0.007 | 174° / -18° / 0.000 | 178° / -10° / -0.020 | #51, 24.3° / 23.8°, no |
| slope | 13 | #45 (granite, 15.3°) | 0.231 | 166° / -76° / -0.192 | 159° / -79° / -0.196 | 157° / -80° / -0.196 | #45, 26.5° / 26.6°, no |
| slope | 15 | #68 (forest_duff, 24.0°) | 0.294 | -101° / -86° / -0.270 | -64° / -86° / -0.276 | -75° / -87° / -0.275 | #68, 26.6° / 26.4°, no |
| slope | 18 | #58 (granite, 17.0°) | 0.184 | 179° / -50° / -0.058 | -180° / -49° / -0.057 | -180° / -49° / -0.058 | #58, 23.0° / 23.2°, no |
| slope | 19 | #65 (granite, 24.4°) | 0.26 | -3° / -83° / -0.297 | -4° / -80° / -0.299 | -4° / -79° / -0.301 | #66 (re-drawn from #65), 25.0° / 24.9°, no |
| slope | 22 | #65 (granite, 24.4°) | 0.258 | -0° / -81° / -0.305 | -1° / -78° / -0.307 | -1° / -78° / -0.309 | #65, 31.7° / 31.8°, no |
| slope | 23 | #62 (forest_duff, 19.6°) | 0.228 | 180° / -69° / -0.155 | 179° / -75° / -0.191 | 177° / -84° / -0.247 | #62, 24.7° / 24.2°, no |
| slope | 24 | #51 (dirt_trail, 6.3°) | 0.236 | 179° / -36° / -0.020 | 179° / -27° / -0.010 | 180° / -18° / -0.015 | #51, 23.5° / 23.1°, no |
| slope | 26 | #68 (forest_duff, 24.0°) | 0.285 | -31° / -87° / -0.287 | -97° / -89° / -0.285 | -170° / -88° / -0.280 | #68, 26.2° / 27.3°, no |
| slope | 29 | #69 (granite, 24.9°) | 0.197 | 173° / -53° / -0.061 | 173° / -54° / -0.064 | 173° / -55° / -0.070 | #69, 23.9° / 24.0°, no |
| slope | 30 | #81 (granite, 22.4°) | 0.201 | -170° / -62° / -0.024 | -171° / -61° / -0.017 | -173° / -61° / -0.019 | #81, 18.8° / 19.4°, no |
| slope | 31 | #63 (granite, 22.4°) | 0.336 | 180° / -78° / -0.209 | -162° / -81° / -0.230 | -120° / -85° / -0.250 | #63, 27.8° / 27.8°, no |
| slope | 33 | #47 (dry_meadow, 11.9°) | 0.23 | -179° / -62° / -0.117 | -178° / -66° / -0.133 | -171° / -70° / -0.151 | #47, 26.7° / 26.5°, no |
| slope | 36 | #56 (granite, 18.9°) | 0.163 | 176° / -64° / 0.014 | 176° / -63° / 0.018 | 176° / -64° / 0.014 | #56, 19.3° / 19.6°, no |
| slope | 38 | #72 (forest_duff, 20.3°) | 0.245 | 156° / -90° / -0.293 | 11° / -90° / -0.293 | 2° / -90° / -0.293 | #60 (re-drawn from #72), 14.4° / 14.1°, no |
| slope | 42 | #54 (forest_duff, 16.6°) | 0.208 | -146° / -89° / -0.281 | -11° / -88° / -0.293 | -2° / -90° / -0.293 | #54, 26.2° / 26.1°, no |
| slope | 43 | #54 (forest_duff, 16.6°) | 0.212 | 49° / -88° / -0.285 | 27° / -89° / -0.290 | 167° / -90° / -0.291 | #54, 26.5° / 26.4°, no |
| slope | 48 | #43 (dry_meadow, 9.7°) | 0.146 | -8° / -87° / -0.060 | 168° / -82° / -0.055 | 172° / -69° / -0.048 | #43, 16.9° / 16.8°, no |
| slope | 50 | #80 (forest_duff, 17.0°) | 0.242 | -3° / -35° / -0.381 | -0° / -35° / -0.393 | 0° / -35° / -0.390 | #80, 21.4° / 21.2°, no |
| slope | 51 | #36 (forest_duff, 16.8°) | 0.229 | -160° / -82° / -0.231 | -143° / -87° / -0.270 | 36° / -90° / -0.292 | #36, 25.4° / 25.4°, no |
| slope | 53 | #49 (forest_duff, 21.1°) | 0.353 | 3° / -90° / -0.293 | 50° / -90° / -0.293 | -91° / -90° / -0.293 | #61 (re-drawn from #49), 23.6° / 23.7°, no |
| slope | 56 | #62 (forest_duff, 19.6°) | 0.226 | -178° / -80° / -0.222 | -179° / -80° / -0.223 | -180° / -80° / -0.224 | #62, 24.9° / 24.5°, no |
| slope | 57 | #45 (granite, 15.3°) | 0.217 | -164° / -80° / -0.204 | -162° / -81° / -0.205 | -163° / -80° / -0.205 | #45, 26.6° / 26.6°, no |
| slope | 62 | #54 (forest_duff, 16.6°) | 0.208 | -28° / -89° / -0.291 | -1° / -88° / -0.295 | -167° / -90° / -0.292 | #54, 26.1° / 26.2°, no |
| slope | 63 | #47 (dry_meadow, 11.9°) | 0.231 | 180° / -65° / -0.133 | -174° / -69° / -0.150 | -161° / -74° / -0.170 | #47, 26.3° / 26.0°, no |
| slope | 65 | #73 (granite, 25.0°) | 0.246 | -131° / -84° / -0.235 | -131° / -84° / -0.235 | -141° / -83° / -0.234 | #73, 28.7° / 28.4°, no |
| slope | 68 | #63 (granite, 22.4°) | 0.336 | -31° / -84° / -0.284 | -28° / -83° / -0.285 | -31° / -84° / -0.284 | #63, 32.5° / 32.9°, no |
| slope | 76 | #66 (forest_duff, 23.2°) | 0.233 | 96° / -87° / -0.269 | 55° / -87° / -0.276 | 77° / -88° / -0.278 | #66, 25.6° / 25.1°, no |
| slope | 78 | #82 (forest_duff, 24.4°) | 0.256 | 160° / -90° / -0.293 | -0° / -90° / -0.293 | 5° / -90° / -0.293 | #82, 27.7° / 28.3°, no |
| slope | 79 | #66 (forest_duff, 23.2°) | 0.228 | 39° / -87° / -0.286 | 47° / -89° / -0.289 | 179° / -88° / -0.285 | #66, 25.8° / 25.4°, no |
| slope | 81 | #42 (sand_bank, 8.1°) | 0.157 | 174° / -66° / -0.040 | 177° / -60° / -0.015 | 176° / -57° / -0.012 | #42, 19.5° / 19.3°, no |
| slope | 82 | #39 (dry_meadow, 11.8°) | 0.166 | -180° / -43° / -0.039 | -180° / -37° / -0.025 | 180° / -32° / -0.018 | #39, 20.9° / 21.2°, no |
| slope | 83 | #69 (granite, 24.9°) | 0.2 | 171° / -65° / -0.118 | 170° / -68° / -0.139 | 167° / -74° / -0.169 | #69, 23.7° / 23.9°, no |
| slope | 84 | #39 (dry_meadow, 11.8°) | 0.169 | 172° / -42° / -0.019 | 172° / -37° / -0.007 | 173° / -32° / 0.001 | #39, 20.8° / 20.6°, no |
| slope | 86 | #61 (granite, 20.8°) | 0.197 | -178° / -42° / -0.024 | -178° / -39° / -0.017 | -178° / -37° / -0.012 | #61, 23.2° / 23.3°, no |
| slope | 92 | #39 (dry_meadow, 11.8°) | 0.176 | -174° / -64° / -0.115 | -172° / -65° / -0.122 | -171° / -67° / -0.130 | #39, 20.8° / 20.6°, no |
| slope | 95 | #55 (dry_meadow, 17.0°) | 0.268 | 18° / -90° / -0.293 | 5° / -90° / -0.293 | 15° / -90° / -0.293 | #85 (re-drawn from #55), 5.2° / 6.8°, no |
| slope | 96 | #57 (forest_duff, 18.3°) | 0.215 | -156° / -84° / -0.244 | 144° / -89° / -0.286 | 153° / -90° / -0.292 | #57, 24.6° / 24.6°, no |
| side | 0 | #53 (granite, 16.7°) | 0.363 | 143° / -0° / 0.493 | 138° / -3° / 0.493 | 133° / -5° / 0.482 | #45 (re-drawn from #53), 23.1° / 22.9°, no |
| side | 1 | #21 (granite, 11.6°) | 0.258 | 1° / -40° / -0.386 | 0° / -40° / -0.388 | 0° / -41° / -0.386 | #21, 23.4° / 23.4°, no |
| side | 26 | #75 (granite, 26.8°) | 0.28 | 94° / 1° / 0.205 | 101° / 1° / 0.209 | 109° / 1° / 0.209 | #75, 27.4° / 27.2°, no |
| side | 29 | #86 (forest_duff, 28.1°) | 0.398 | -43° / -8° / -0.299 | -42° / -5° / -0.321 | -40° / -1° / -0.339 | #86, 19.7° / 18.7°, no |
| side | 30 | #77 (granite, 26.4°) | 0.338 | 84° / 4° / 0.199 | 89° / 5° / 0.205 | 94° / 5° / 0.214 | #77, 30.0° / 29.3°, no |
| side | 54 | #63 (granite, 22.4°) | 0.383 | 147° / 3° / -0.004 | 154° / 3° / 0.001 | 161° / 3° / -0.004 | #63, 32.1° / 32.2°, no |
| side | 75 | #63 (granite, 22.4°) | 0.392 | 104° / -5° / -0.115 | 107° / 2° / -0.117 | 111° / 5° / -0.089 | #63, 32.5° / 32.1°, no |
| side | 78 | #5 (granite, 29.1°) | 0.473 | 23° / -47° / -0.249 | 25° / -50° / -0.242 | 27° / -54° / -0.237 | #5, 33.8° / 33.6°, no |
| side | 79 | #83 (granite, 29.9°) | 0.463 | -101° / -4° / 0.023 | -109° / -5° / 0.017 | -116° / -6° / 0.015 | #83, 34.1° / 34.2°, no |
| side | 83 | #84 (granite, 27.6°) | 0.316 | -88° / 5° / 0.220 | -93° / 4° / 0.226 | -99° / 4° / 0.233 | #84, 27.6° / 27.5°, no |
| side | 85 | #21 (granite, 11.6°) | 0.258 | 0° / -73° / -0.325 | -0° / -80° / -0.310 | 0° / -87° / -0.297 | #21, 32.6° / 32.4°, no |
| steps | 41 | #42 (sand_bank, 8.1°) | 0.159 | 177° / -57° / -0.004 | 175° / -57° / -0.026 | 169° / -59° / -0.064 | #42, 19.5° / 19.4°, no |


Root-cause statistics (old spawn, all 300 starts, `gap_old.csv`):

| task | false-tipped starts: max wheel gap min / median / max (m) | plane tilt under the wheels (deg) | starts that survived: max wheel gap median (m) | lowest wheel gap over all starts |
|---|---|---|---|---|
| slope | 0.137 / 0.229 / 0.353 (n = 46) | 13.5 / 21.0 / 26.9 | 0.079 (n = 54) | +0.022 m |
| side | 0.258 / 0.363 / 0.473 (n = 11) | 17.7 / 28.8 / 32.8 | 0.156 (n = 89) | +0.016 m |
| steps | 0.159 (n = 1) | 15.7 | 0.065 (n = 99) | +0.013 m |

Settle trace, old spawn, slope seed 4 (patch #54, forest duff). The robot starts level, wheels at z −0.104 m, with
the rear wheels ~0.2 m above the ground. Free fall for 0.15 s (vz −1.12 m/s), then pitch −7.6° (0.20 s) → −30°
(0.30 s) → −62° (0.55 s) → −83° (0.65 s), roll 150–180° from 0.70 s. At the end of the settle (= episode t = 0) the
pose is roll 68°, pitch −88°. Same start with the fix: plane tilt 21.2°, no contact penetration, and pitch −25.8° /
roll 4.9° at t = 0.

Heightfield check (`hfcheck.py`): `mj_ray` on the MuJoCo patch hfield against `tasks_env._yos_h` at 822 points on
5 patches: median 0.0 mm, p99 0.4 mm, max 2.9 mm.

## 4. Tests

`~/swerve_metrics/fastsim/mujoco/test_yos_spawn.py` (about 15 s, 1 process):

```
PASS false tips gone on 58 previously affected Yosemite starts 
PASS upside-down robot counted as tipped at the first step t = 0.05 s (no grace period)
PASS roll-kicked robot (side seed 2) counted as tipped at t = 0.20000000000000004 s
PASS roll-kicked robot (slope seed 0) counted as tipped at t = 0.20000000000000004 s
PASS roll-kicked robot (steps seed 0) counted as tipped at t = 0.20000000000000004 s
PASS slope seed 3: synthetic slots bit-identical to the pre-fix env (draws True, reset True, 1 s True)
PASS side seed 5: synthetic slots bit-identical to the pre-fix env (draws True, reset True, 1 s True)
PASS steps seed 7: synthetic slots bit-identical to the pre-fix env (draws True, reset True, 1 s True)
PASS stuck seed 11: synthetic slots bit-identical to the pre-fix env (draws True, reset True, 1 s True)
PASS ditch seed 13: synthetic slots bit-identical to the pre-fix env (draws True, reset True, 1 s True)
ALL PASS

```

## 5. Notes / residual risks

- **Comparability.** Every Yosemite number before 25 Dec 05:01 (`succ_*_yos`, and the overall `succ_slope` /
  `succ_side`, half of whose episodes are on patches) is biased down by the false tips. Use section 2's fixed-env
  column for the paper / reports. Synthetic `*_flat` numbers are unaffected.
- **Residual edge case (found, not fixed).** Side seed 15 (patch #74, 31° under the wheels): the braked robot slides
  0.65 m down during the settle and starts at z = −0.446 m. That is 4 mm above the "fall" line of the step() test
  (`zb − max(zg, −0.3) < −0.15`, i.e. z < −0.45 m wherever the patch lies below −0.3 m). It is flagged at 0.15 s
  with the scripted controller. More generally: where a patch drops below −0.5 m inside the 6 × 6 m area, the
  `under` catch plane (z = −0.5) replaces the real ground, and `heights()` clamps there too. A robot that legitimately
  drives or slides down there counts as "fallen". This rarely matters for slope (the robot drives uphill from
  x = −0.8), but it can for side. Suggested follow-up (not done, to keep this change minimal and the measurement
  consistent): lower the catch plane / clamp below each patch's minimum, or require starts to be ≥ 5 cm inside the
  fall limit.
- **GPU env** (`fastsim/gpu_rl/gpu_env.py`, not edited). It has the same tip test (line 504) and the same 1 s braked
  settle, but it runs only stuck + ditch. Its MJCF has the Yosemite hfield removed (`gpu_model.py`), so it has no
  Yosemite spawns and is not affected. The running GPU trainer keeps its loaded module. A restart (`--resume`) would
  load the new `tasks_env.py`, whose stuck / ditch draws are bit-identical (tested).
- Running processes (the final eval, already finished at 04:58, and the GPU trainer) were not touched.
