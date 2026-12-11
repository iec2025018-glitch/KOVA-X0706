# Re-run review (11 Dec, written ~15:30), read-only except item 5

This review launched no sims and killed no processes. The only change is the os._exit fix to `lb_drive_test.py` (item 5).

**BMS check:** I grepped every motor run's logs for `battery LV` / `BMS CUT`. There were **zero hits anywhere**.
- The warning code was installed at 13:21. Runs started after that carry it: the η0.297 Rubicon gate (14:16), fastsim rough (13:53), spin_gate (14:13), probe4 (13:33) and mix3 (13:54).
- The η0.6 Rubicon gate started at 13:16, so it has the clamp but not the warnings. Its evidence is covered under item 1.

**Exit-time segfaults (rc 139, all after REPORT):** fastsim `rough_traj.py`, `spin_gate_test.py`, `yos_rock_test.py` and `lb_drive_test.py`.
- In each case the data was complete before the crash.
- All four use `gz.transport` plus rclpy, so this is the same teardown crash as eval_mixed.
- Only lb_drive_test was fixed here. The other three should get the same os._exit.

**Cosmetic:**
- `world up after 25910s` (rq2) and `9550s` (stab101): the harness `SECONDS` counter is not reset.
- `rq2_harness.sh:28 /proc/N/environ: Permission denied`: the harness scans root-owned PIDs; harmless.
- `stability_guard` "process has died, exit code 1" in both Rubicon spawn logs: this is an `ExternalShutdownException` at cleanup, not a mid-run death.

## 1. Rubicon gates with the motor slope overlay: both VALID (rc 0, GT present, no BMS)

The overlay is active in both runs (nav log):
- η0.6: slope lethal 14.1−2 = **12.1°**, uphill 4.9–6.1°.
- η0.297: **5.2°**, uphill 2.0–2.6°.
- Global terrain lethal cells:
  - η0.6: 261/3443 at start, rising to about 1723/7924 (8–22 %).
  - η0.297: 1910/3539 at start, rising to 5113/8265 (**54–62 % lethal**).

| | motor06 (old, no overlay) | slope η0.6 | motor (old, no overlay) η0.297 | slope η0.297 |
|---|---|---|---|---|
| attempted / succeeded | 4 / 3 (SLOW_SIM) | 6 / 3 (SLOW_SIM after goal 6, rtf 0.197) | 7+ / 3 | 10 / **0** |
| goal 4 | CANCELED, rolled back 0.57 m, final pitch −13.9° | ABORTED 105 after 133.6 s; z **+5.5 cm** (climbed), final pitch 4.4° | 105, stuck in dip | 105, stuck |
| min stability margin | 21.03 | 24.12 | 28.58 | 29.21 |

**η0.6 (as expected in part):**
- Goals 1–3 succeeded in 8–10 s (0.07–0.12 m GT error), the same as before.
- **Goal 4 no longer rolls back.** It stayed off the 14° slope, backed 0.37 m and climbed 5.5 cm. It then failed with "failed to make progress" after 2 spin/backup recoveries. That is a **slow** fail (705 s wall), not a detour or a fast fail.
- Goal 5 failed with 206 "Goal was in lethal cost" after a 9.7 m wander (144 s).
- **Goal 6 is suspicious.**
  - It hit the wall timeout 7.9 m from its goal after a 14.5 m excursion. The robot ended 3.5 m *east* and **0.33 m lower** (downhill).
  - There were 53 soft resets and 4 "failed to make progress", and the spin failed on Collision Ahead.
  - A BMS cut cannot be checked here (the binary predates the warnings). Goal 4 climbed and goal 5 drove 9.7 m, so there was no cut through goal 5. The downhill-only goal 6 is unverified.

**η0.297 (as expected in part):**
- 4 goals got a **fast** 206 "Goal was in lethal cost", in ≤1 s.
  - This includes goal 1, which the no-overlay run reached.
  - One replan got 208 "no valid path".
- Goal 2 drove 1.86 m and then ended **trapped** at world (−6.82, −1.81).
- The 5 goals after that each failed slowly with 105, moving 0.04–0.08 m in about 107–122 sim-s (520–610 s wall each, about 45 min wasted). Backup timed out and spin hit "Collision Ahead".
- Final pitch was 1–2.5° and roll 3.2°, so it is stuck in a local pocket (rock or lethal ring), not on a steep grade.
- Suggestion: abort remaining goals early once the robot has moved less than 0.1 m in 2 consecutive goals.

**Was the robot ever above the cap?** There is no continuous GT trace. I derived it from the min `/stability/margin_deg` (IMU). The binding edge is ±x, with a limit of 35.3/35.6° at lift 0, so the numbers below are upper bounds on pitch:

| run | max pitch | cap | verdict |
|---|---|---|---|
| η0.6 goals 1–5 | ≤ 7.8° | 12.1° | under the cap; under the 8.1° sim hold |
| η0.6 goal 6 | ≈ 11.2° | 12.1° | **under the cap, but above both holds** (6.7° design / 8.1° sim) |
| η0.297 goal 2 | ≈ 6.1° | 5.2° design / 7.4° sim | **above the design cap**, below the sim cap |
| η0.297 while trapped | 2.1–4.5° | | at about the 4.0° sim hold |
| motor06 (old) goal 4 | ≈ 14.3° | | far above |

Body pitch is not along-track grade, and it includes bump transients.

**Resolved:** the η0.6 roll-back on the 14° slope. **Not resolved:** the slow failures and the η0.297 trap. Rubicon is essentially off-limits at η0.297 under the 5.2° cap.

## 2. fastsim rough Rubicon: Gazebo run VALID; lite is **NOT validated** on rough terrain

**The Gazebo run is valid:**
- No BMS warnings, motor model η0.297 (the same yaml default as lite).
- The jsonl is complete: 1033 samples over 23 s, with `REPORT` written.
- rc 139 is the exit segfault.
- `rough_compare_rerun.out` is identical to `rough_compare.md`.

| | invalid (BMS) | re-run |
|---|---|---|
| pos err RMS / max / final | 0.418 / 1.043 / 1.043 m | **0.272 / 0.768 / 0.768 m** |
| yaw err RMS / final | 57.3° / +78.1° | **38.9° / +52.7°** |
| roll / pitch err RMS | 5.7 / 7.0° | 4.0 / 4.1° |
| path gz / lite | 1.20 / 1.95 m | 1.38 / 1.95 m |
| gz steer step t90 / settle | 2.31 / 2.47 s | **0.73 / 0.88 s** (lite 0.59 / 0.64) |

**Segments that agree:** forward (0.906 vs 0.928 m) and the first crab (0.080 vs 0.074 m).

**Segments that disagree:**
- **Spin** at 0.6 rad/s for 3 s: gz +21.4°, lite +70.8°. The command was about 103°.
  - gz roll was 6–8° there; wheel max |w| 4.2 rad/s.
- **Reverse diagonal:** gz 0.211 m, lite 0.517 m.
- **Crab −y:** gz 0.010 m, lite 0.334 m.
- **Arc:** both ≈ 0. gz pitch was −4.7 to −6.2°, above the 4.0° η0.297 sim hold, so the gz stall there is plausible.

**Other differences:**
- Per-segment steering settle under load is 2.2–2.4 s in gz vs 0.6–0.9 s in lite.
- The gz rear-right module ends at 70–71° vs 90° commanded. The driver logged "module(s) [3] not aligned after 1.5 s".
- gz pitch reaches 14.1° at spawn.

**Conclusion:**
- The BMS artefact is gone, and the free-steering transient now roughly matches.
- But lite over-predicts mobility in the motor-limited, loaded regime: spin on a side slope, uphill crab, and steering under load.
- After 8 s, the divergence is mainly yaw (+50°).
- Lite also has no rock colliders.
- **RL on rough terrain stays gated.** First: (a) re-run with η0.6 or on terrain under the hold limit to separate the motor stall from contact effects; (b) compare lite wheel torque/stall against gz on a 6–8° side slope; (c) add a steering-under-load lag.

## 3. spin_gate: VALID run (no BMS, η0.297), but the A/B is **not conclusive**

The results are almost identical to the suspect run, so the BMS suspicion is cleared. The same metrics are null.

| | per-module arc / crab | common arc / crab |
|---|---|---|
| fight_s | 0 / 0 | 0 / 0 |
| sat_s (of 1.5 s) | 1.42 / 1.28 | 1.36 / 1.47 |
| capped_s | **0.84 / 1.00** | **0.10 / 0.14** |
| t80 | null | null |

- **Only capped_s separates the modes.** That separation is reproducible across both runs.
  - It is near-tautological: the common gate withholds wheel requests while the modules swing.
- fight_s is 0 in both modes, so the servo fight the gate targets never appears.
- t80 is unreachable: a 1.5 s window is shorter than gz steering settle (about 2.2 s for a spin, item 2). Use a ≥4 s window and yaw at 2/3 s.
- **Flag:** peak wheel effort is 1.55–1.60 N·m, but the motor model's stall torque is 0.107 N·m. sat_s therefore measures the gz velocity-controller effort cap, not motor torque. Check the wheel effort limit vs the motor model.

## 4. Reconfiguration: probe4 VALID; mix3 **half INVALID**

### probe4 (rc 0, no BMS)

| row | probe3 | probe4 m330 (η0.297) | probe4 η0.6 |
|---|---|---|---|
| side20_narrow_h80 | PLACE FAILED, sentinel values | guard_stop, margin −2.9 (roll 26.4) | same |
| side20_home_h0 | 0.0 m (BMS) | **1.49 m ok** | 1.50 m ok |
| side15_narrow_h80 | guard_stop 3.7 | guard_stop 3.7 | same |
| gap560_w-090 | 0.002 (BMS) | **2.80 m ok** | 2.80 m ok |
| slope5_h0 | η0.6 pitch 46.6 / margin −10.3 | 1.42 m **fail** (pitch 6.4) | **1.95 ok, pitch 6.4, margin 29.2** |

- **The BMS fix worked.** m330 now moves.
- **The side placement fix worked**, with no sentinel values.
- **The guard_stop relabel worked.**
- **The slope5 crest cap worked:** pitch is now 6.4° instead of 46.6°. η0.297 failing 5° matches the slope README.
- **Flag:** side20_narrow rests stably at 26.4° while the guard's table gives about 24° (margin −2.9). stab101 also measured tip about 2.3° above the guard table. The guard is conservative.

### mix3 (rc 0, all η0.297; no η0.6 mixed run exists)

| mode | outcome | progress |
|---|---|---|
| anticipatory | failed | **9.89 / 11.5 m**, best so far (mix1 −0.64 m) |
| reactive | timeout | x = 0.00 m, **INVALID** |
| fixed_home | timeout | x = −0.01 m, **INVALID** |
| fixed_narrow_high | failed | 5.49 m (mix1 5.19 m) |

- **anticipatory:** it stopped at the ditch, flagged impassable (step_too_high), and `extraction_exhausted` (traction_vector fail).
  - Ditch pitch 18.7°, slip 1.0, v_batt min 11.29 V, no BMS.
- **fixed_narrow_high:** 5 hanging events, 5/5 extractions OK, guard slow for 17.7 s.
- **reactive and fixed_home are INVALID:**
  - `vx_cmd` was 0 for the whole run, and mission_bt logged nothing after startup.
  - The trace showed branch `failed` and flag `step_too_high` from t = 0.1 s, which looks stale.
  - The robot started at z 0.317 m and pitch −5° (normal: 0.25 m, 0°).
  - The restarted motor_model never logged "vehicle mass": the fixed_home state is None, and the reactive "restarted" SoC is 0.793, a stale message from the old node.
  - These are harness/stack start failures, not BT results. The progress-window fix is still untested for these two modes.

## 5. LB drive2 segfault: exit-time crash, data complete in count. Fix applied

- All 11 `REPORT` lines and `DONE` printed before `lb_harness.sh: line 41 Segmentation fault`.
- `drive_results.json` (14:12) holds all 30 keys.
- **Fix:** `lb_drive_test.py` now writes the json with `with open` and ends `print('DONE', flush=True); os._exit(0)`.
  - Backup: `masqiller_tests/results/lb_drive_test.py.pre_segv`.
  - Installed atomically, mode 664 kept, py_compile OK.

**Validity flags (data present but questionable):**
- **4 `placed: false` rows:**
  - side_15_narrow|lb and side_20_narrow|off read `dy −17.497 / −20.0, roll 0`. That is a stale pre-teleport pose at sample 10. Their stats match the sibling rows (on the slope), so these are probably false negatives.
  - side_20_narrow|level and lb fail the 5° check at roll 25.2° on 20°: a natural spring lean of 5.3°. Use the probe.py tolerance.
- **trac_side15|lb did nothing:** lifts stayed at 0 and FL load was constant at 29.7 N, identical to `off`. trac_flat|lb did actuate. The traction mode did not act on the side slope.
- `modes` is empty in all 11 new rows, which breaks the mode logging.
- side_*_narrow lb == level (lift saturated at 80 mm).

## 6. Yosemite penetration ("ODE vs Bullet" = DART with the ode vs bullet collision detector)

| case | max / mean penetration (mm) | RTF rest / drive | memory |
|---|---|---|---|
| ode_meadow (10:19) | 0.5 / 0.1 | 0.24 / 0.30 | 1795 MB |
| bullet_meadow | 0.8 / 0.1 | 0.31 / 0.34 | 1536 MB |
| ode_granite | **0.3 / 0.1** | 0.35 / 0.36 | 1793 MB |
| bullet_granite | 1.4 / 0.2 | 0.35 / 0.33 | 1536 MB |

- Paths agree within 5–9 cm. Both are 1–3 % of the 40 mm wheel radius.
- The RTF differences are confounded: the runs were at different hours with different concurrent load.
- **Recommendation:** keep DART + `ode` (the production Yosemite worlds already use it). Bullet saves about 260 MB and gives no accuracy gain.

**rock_hit2 is INVALID** (the result says PASS):
- The robot crawled a steady 0.05 m/s instead of 0.3 m/s: 0.48–0.54 m in 10 s.
  - That is the same 0.54 m as the 02:09 failure, so the cmd-thread fix did not cure it.
- It ended 1.6–1.9 m short of every rock surface, with `contact_topics: []` and no wheel_pen. "blocked" is vacuous.
- The cause is still to be found. No motor_model is in that launch, so look at cmd_timeout or the driver.

## 7. Group-3 partials

**RQ2 ideal** (19 ROWs, which reproduce run 1 within about 0.04 m):

| course | successes | detail |
|---|---|---|
| C8 (FL in a 75 mm hole) | **2/10** | S0r reverse 0.82 s; S1 rocking 0.85 s |
| C5 (front axle in a 60 mm ditch) | **0/9** | every strategy fails |

- C8 failures: S0f, S2, S2b, S3, S4 and the new unload variants S2u/S3u/S4u.
  - Lift strategies raise peak pitch to 26–35° and roll to 34° (S4).
- C5: peak pitch reaches 33.5° with zero progress (|dx| ≤ 0.09 m).
- Escape needs the motor runs (m330 and η0.6 are in progress).

**stab101 tilt** (electronics, narrow track, tip at uphill wheel lift 4 mm; rc 0):

| case | measured | predicted | slide at tip |
|---|---|---|---|
| roll_right, lift 0 | 30.71° | 31.17° | 0.1 mm |
| roll_right, lift 40 mm | 27.98° | 28.45° | 5.4 mm |
| pitch_back, lift 0 | 36.36° | 36.88° | 0.3 mm |
| pitch_back, lift 40 mm | 33.53° | 34.07° | 4.6 mm |

- Every case tips **0.46–0.54° earlier** than predicted.
- Body-to-table angle at tip is 7.7° in roll and 6.5° in pitch (suspension compliance).
- This is a tilt-table run, not a 3-wheel/fault run. The narrow roll tip is about 2.3° above the guard table (28.4°).
