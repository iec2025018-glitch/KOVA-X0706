# Re-run review (11 Dec, written ~13:00), read-only

This review launched no sims and changed no code. The only extra runs were offline scripts: `steer_encoders/sim/analyze.py`, `loc/analyze.py` and `loc/replay.py dev3 vo`.

**Cross-cutting harness bug:** the wrapper scripts print the exit code with `echo "$(date +%T) X rc $?"`. Inside that echo, `$?` is the exit code of the `$(date)` substitution, so it is always 0. This affects `rerun2.sh`, `rerun3.sh`, `run_all2.sh` and `run_all3.sh`. For example, `reconfig_bt/rerun2.log` says "mix2 rc 0" while `mix2.txt` says rc=134. Only the harness `.txt` outputs can be trusted for exit codes.

## 1. Steering encoders: B_open2 and C_closed3, both VALID (rc 0, 6/6 controllers, ground truth present)

Metrics from `analyze.py`. Comparisons are new run vs old run (B_open2 vs B_open, C_closed3 vs C_closed).

| | B_open (old) | B_open2 | C_closed (old) | C_closed3 |
|---|---|---|---|---|
| kerb max \|true angle\| | **257.7°** | **90.0°** | 88.8° | 89.2° |
| kerb belief err mean / max / final (°) | 44.7 / 182 / 62.4 | 33.7 / 178 / 59.4 | 0.54 / 3.7 / 0.79 | 0.50 / 3.0 / 0.25 |
| kerb lost steps (detected) | 352 (0) | 303 (0) | 412 (443/443) | 208 (472/472) |
| kerb stop hits per module | n/a | 398/337/21/33 | n/a | 0/0/0/0 |
| reversals belief max (°) | 5.1 | 6.2 | 2.2 | 2.25 |
| spin belief max (°) | 14.7 | 15.7 | 3.0 | 2.65 |
| kerb path err vs ideal, max (m) | 0.19 | 0.13 | 0.013 | 0.010 |

- **Fixed:** the ±90° hard stop now works. True angle stays at or below 90.0° and stops are hit hundreds of times in the open-loop kerb test.
- The open-loop kerb belief max is still 178°. That is the plant pinned at one stop while the board believes it is near the other, so it is real (bounded at 180°), not an artifact.
- Closed loop vs open loop on the kerb: mean belief error drops about 68× and every loss is detected.
- **Suspicious 1:** C_closed3 kerb final pointing error is 71.6° (C_closed was 77.9°). Front-left ends at +41° while its target is −30.5°, with belief error 0.25° and the LOSS flag latched (flags 21). The board knows where the module is but cannot drive it back against the kerb. This is a torque/stall limit, not an encoder fault.
- **Suspicious 2:** the `_homing` entry from `analyze.py` is wrong for C_closed3. The main jsonl stamps its startup rows at t=0, so the boot file gets excluded. From `C_closed3_stp_boot.jsonl` directly: homing starts from 17/−32/57/−7° (about 0.1 s after power-up from 20/−35/60/−10°), the error peaks at 2.2° during the swing, and it is under 0.35° within about 0.4 s. The analyze.py boot-merge should ignore t=0 rows.

## 2. Soil: D2 and C2, both VALID (REPORT complete). The "Killed" lines are the harness's own cleanup of the bridge and launch.

- **D2 (rigid strip, 30 s):** escaped on all four wheels, progress 4.47 m. D (20 s) reached 2.93 m and did not escape. Slip ≈ 0 and sinkage 0, as expected on rigid ground. **Fixed.**
- **C2 (rest, 1 ms world, soil model on):** `soil_test_1ms.sdf` differs from `soil_test.sdf` only in `max_step_size` 0.001. The spawn log confirms soil_contact is running with 4 soils.
  - bed_loose sinkage is now **19.19 mm** (C, stale world: 29.48 mm). That equals the collision offset (19.19) and `z_rest_model_trueW` (19.19).
  - compact / firm / clay: 2.19 / 2.19 / 2.53 mm, equal to their trueW values.
  - The reported-W model gives 2.42 / 2.89 / 21.7 mm, about 10–13 % high. This is the 1+β (β 0.170) spring artifact, consistent with the pending correction. **Fixed.**
- **Caveat:** C2 re-ran only `rest`. C's drawbar-pull numbers are still from the stale world and still carry the uncorrected spring load. `drift_3s_mm` is exactly 0.0 everywhere, which may be quantised.
- **Background issue:** "front_left_upper_arm_joint command out of limits" appears in every soil run (10 times in C2, 2 in D2, 141 in A). It is pre-existing and worth a separate look.

## 3. Reconfiguration

**mix2 is INVALID.** rc=134: `eval_mixed.py` aborted with a gz.transport pybind TypeError at the end. All 4 modes "failed" at x_end 0.0–0.31 with bt_stuck=1.

- In the first run (anticipatory), the robot stopped moving at t≈8.7 s. After that, x stayed frozen at 0.3139 m and slip at 0 while vx_cmd was +0.12, then −0.2 and +0.2.
- In every later run, x moved less than 1 mm despite vx_cmd 0.2.
- So the drive chain died early. This is not a BT result, and the progress-window fix is **untested**.
- For comparison, mix1 moved: up to 5.19 m, with 5 extraction attempts per mode.
- No node death shows in `spawn_mix2.log` before shutdown, so the root cause is still to be found.
- Re-run needed.

**probe3 is VALID** (rc 0), except one row.

- **side20_narrow_h80 is still INVALID:** PLACE FAILED, roll 26.4° on a 20° board, and its row holds sentinel values (90 / −9 / 9).
- Fixed rows: side20_home_h0 places at 21.1°. With η0.297 it moves 0.0 m; with η0.6 it moves 1.50 m (success).
  - side15_narrow_h80 places at roll 19.8° on 15°, which only just passes the 5° placement check. The guard stops it with margin 3.7°, about 6° once the 2–3° early-tip bias is removed.
- step, ditch and gap rows match probe1 within about 0.01 m. gap560: η0.297 moves 0.002 m, η0.6 moves 2.80 m.
- **Suspicious:** in `slope5_h0` with η0.6, the robot drives past the ramp crest at x≈2.12 and pitches nose-down to 90°, giving peak_pitch 46.6 and min_margin −10.3. It still counts as success because x > 1.7. In probe1 the same row was 6.4° / 29.2. The run should be capped at the crest, or the pitch/margin columns for this row are contaminated.

## 4. Load-balancing tilt: VALID, 10/10 cases. pitch_lb got REPORT and DONE; the python segfault (rc 139) came at exit.

- **pitch_lb:** outcome `max`, no tip. The table saturated at **35.76°** measured (commanded up to 50°), so the tip angle is only known to be ≥35.8°.
  - pitch_off tips at 32.17° and pitch_level at 34.89°. All of these read about 2–3° early (β 0.170 at 1 ms).
  - Minimum load at the end: 11.1 N; guard margin 8.8°.
  - The lift hunts: 56.9 → 45.4 → 79.9 mm across 5/10/15°, with 4 lift reversals. Body pitch at 5° is −5.65°, i.e. over-corrected.
- **Neither file is complete on its own:**
  - `tilt_results.json` = the 9 old cases without `load_wheel_N` + the new pitch_lb.
  - `tilt_results_springfix.json` = the 9 cases with `load_wheel_N`, but no pitch_lb.
  - Apart from `load_wheel_N`, the 9 shared cases are identical. Merge springfix + pitch_lb.
- **drive_results.json is INCOMPLETE:** chain.log shows `drive rc 124`, a TEST_TIMEOUT. 25 of 30 cases are present; trac_flat level/lb and all of trac_side15 are missing.
  - side_15/20_narrow tipped at rest in every config. This is the same placement bug that was fixed for probe3, so those rows are invalid.
  - up_5 and up_10 stall in all configs, consistent with the η0.297 climb limit.
  - LB makes rocks worse: minimum load 29.9 vs 32.1 N, spread 15.7 vs 11.4, 8 reversals.
  - On side_*_mid, level/lb roughly doubles the load spread compared with off.

## 5. Regression quick2 (`regress/quick2.out`): VALID run, 212 PASS / 6 FAIL / 11 NEW (before: 213/5/11)

- **New failure, do not accept:** `offline.lint.cmd_vel_starvation = 1` at `planning/yosgate_probe/probe.py:317`. That line publishes cmd_vel every 0.5 s wall time. Fix it in code with a faster keepalive or a `# keepalive-ok:` comment. It is a limit check, so `--accept` would not change it anyway.
- **Wind, 3 checks:** the values are the same in first_quick and quick2 (1.106/1.101 m, 1.67°, 3.52°). Safe to accept.
- **Slope v_end, 2 checks:** 0.103 → 0.101 m/s and 0.205 → 0.199 m/s. The baselines were made with the old 1 s window. outcome/progress PASS (the 10° slope stalls, with the "rocking" v_end allowed). Safe to accept.
  - `sim_vc.py` has not changed since 05:02, so the "fix" lives in the baselines, not the measurement.
- **11 NEW:** step75 and the yos.* values look sane. But yos.rtf_* was 0.11–0.14 here and 0.03 in first_quick. Make them info/warn_only, or they will flap.
- **Recommendation:** a full `--accept` would rewrite only the 5 tolerance failures plus PASS drift; pinned and limit checks are untouched. That is safe. Fix the lint first. Alternatively, use `--accept --new-only` and then hand-edit the 5.

## 6. Elevation mapping: all VALID (rc 0). elev_steps2 had finished, so it is included.

| run | off-edge RMSE / max | edge RMSE / p95 / max | false lethal | base_z max err |
|---|---|---|---|---|
| ditch | 3.8 mm / 6 mm | 32 / 64 / 260 mm | 0 | 1.5 mm |
| slopes | 4.6 / 9.2 mm | 117 / 312 / 426 mm | 0 | 2.6 mm |
| climb10b | 7.7 / 95 mm | 92 / 245 / 312 mm | 0 | 5.1 mm |
| steps2 | 3.5 / 16 mm | 31 / 78 / 80 mm | **0** (steps: 31) | 0.8 mm |

- climb10b vs climb10: off-edge RMSE 15.4 → 7.7 mm, and within-2 cm 68 % → 99.8 %.
- **Flag (slopes):** only `floor` is scored. No slope objects are scored at all, and the 0.43 m edge error is unexplained.
- **Flag (ditch):** the ditch floor itself is not an object; only the decks are.
- In both ditch and slopes, gt z and pitch are constant. That looks like kinematic/teleported motion; check this is intended.

## 7. Localisation dev3: VALID, VO PASS

- **VO:** replay processed 1143/1143 frames with 1142 published and 0 rejected. Live coverage is 1.0; dev2 was 0.429 with 37 few_tracked and 14 pnp_fail. There is no drop warning in `evalstack_dev3.log`.
- **VO alone:** 0.037 m/10 m live and 0.039 m/10 m on replay (dev2: 4.3). CPU 7.1 ms mean per frame.
- **EKFs did not improve:** 0.324–0.337 m/10 m (dev2 0.342–0.344), with yaw10 about 7°. Raw wheel odometry is 0.053 m/10 m and yaw10 0.96°. **The EKFs are about 6× worse than wheel odometry alone**, with about 24° of heading drift. This points at the IMU yaw path.
- VO yaw NEES is 0.065 (scale 0.07), so the EKF under-weights VO yaw by about 14×.
- `/imu/data_filtered` has an attitude bias of −8.3° pitch and −3.3° roll (dev2: +2.9° / −5.0°).
- The default EKF got worse: 1.34 m/10 m and 99° yaw at the end (dev2: 0.30 m/10 m, −21°). RTF was 0.16 vs 0.29 in dev2.
- ramp3 was still writing (12:56), so it was skipped.

## Rubicon gate, goal 4: a genuine stall, not caused by RTF

- RTF was 0.155–0.21 throughout, and goals 1–3 succeeded at that RTF.
- During goal 4, the robot got **5× "Failed to make progress"** plus spin and wait recoveries, and **174× "Path validation failed [50]"**.
- It ended 0.57 m further *away* from the goal, at pitch −13.9°. That is more than the η0.6 hold limit (8.49°), so it rolled back.
- The terrain layer allows fore-aft slopes up to 24°/22°/20°, far above what the motor can climb. Derive that limit from the motor model.
- The low RTF only cut the goal's budget, to 125 of the sim-seconds allowed.
- Re-run with fewer concurrent sims to get goals 5+ and a result without the SLOW_SIM flag. Expect goal 4 to fail again until the slope limit is fixed.
