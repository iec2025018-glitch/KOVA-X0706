# 15: 555 board-mode test suite and per-motor safety channel limits (risk suite m2; I2t sizing)

| | |
|---|---|
| Component | NEW `~/swerve_metrics/masqiller_tests/safety/test_board_mode_555.py`; `masqiller_safety/scripts/safety_core.py` (`MOTOR_PROFILES`, `profile_for_variant`); `teensy_sim.py` (board profile by `motor_variant`); `safety_supervisor.py` (`motor_variant` param); `spawn_masqiller.launch.py` (passes `motor_variant` with `safety:=true`); NEW `masqiller_safety/test/test_motor_profiles.py` |
| When | Staged 25 Dec 04:18–04:29, still being edited while this was written (last file mtime 04:29) |
| Status | **Staged, not live** (`codefix_staged/`). Planned: installed at 07:17 if gates pass. The real Teensy firmware is **not** changed. |
| Backup (after install) | `codefix_staged/backup/<path>.pre_codefix`; new files are removed by `install.sh --rollback` |

## Symptom
**m2** (risk suite): `safety/test_board_mode.py` passes 42/42 pinned to the 520, but **15 of 42 fail** with
`MM_VARIANT=gm37_555pm_12v_250rpm_enc MM_DRIVE_MOTOR=555`. The exhibition runs the 555 (default since 24 Dec 22:18).
The m2 notes sort the failures into two groups:
- **Fixture constants (520 numbers):** J mass 14.957; K expects roll-back at 20/25° (the 555 holds); G constant-load
  steady state (0.227 rad/s expected vs 0: the 555 holds); A standstill hold and stop distance (4.7 vs 1.9 mm).
- **Probably real behaviour:** H terminal voltage exceeds the supply by 103 V in a sweep with gz-like ±300 rad/s
  wheel-speed spikes, the same class as the 11 Dec phantom battery load that latched the BMS (change 16). B I2t trip
  1.77 vs 2.0. G wall-preload release peak 3.53 rad/s (> 3.0). D pack sag 10 mV.
- DEFERRED.md (24 Dec): "safety/test_board_mode.py scenarios are sized for the 520 (pinned to it); a 555 version is
  needed if it is used as a gate."

## Root cause
The board model's per-channel limits (`FW_CFG`: i_cont 0.8 A, i2t_max 2 A²s, i_peak 5 A, R 10 Ω) are JGB37-520 values.
A 555 at its ~6.5 A firmware limit is far outside them. A legitimate 25° hold draws about 2.7–3.2 A per wheel, so the
520 limits would trip on normal slope holds (test docstring).

## What was changed (staged)
- `test_board_mode_555.py`: imports the 520 suite unchanged with a 555 fixture (variant gm37_555pm_12v_250rpm_enc,
  VNH5019 preset, current limit 6.5 A, URDF 15.677 kg) and re-derives only the 520-specific scenarios (A, B, D, G, H, I,
  J, K). The physical reasoning for each is in its docstring. The 520 suite is not modified.
- `safety_core.MOTOR_PROFILES`: `jgb37_520` = the old defaults; `gm37_555`: i_cont_a 3.5, i2t_max 30, i_peak_a 7.0,
  i_peak_s 0.02, motor_r25_ohm 1.41. **All 555 values are marked ASSUMED** in the code.
- `teensy_sim` picks the profile from its `motor_variant` param, or from `motor_model.yaml` if empty. Unknown variant →
  FW_CFG with a warning, and the chosen limits are logged.
- `safety_supervisor` applies the profile **only if `motor_variant` is set**. Empty keeps the configured limits, so the
  real robot is unchanged.

## Why this way (sizing reasoning, from `safety_core.py` comments)
- **i_peak 7.0 A**: above the ~6.5 A firmware limit, so the limiter, not the peak trip, governs a stall. Below the 8.5 A
  datasheet stall current.
- **i_cont 3.5 A**: above a legitimate worst-case hold. At 25° and 16.31 kg: m g r sin 25° / 4 = 0.676 N m →
  I0 + τ/(Ko η) = 3.19 A. That is 2.5 × the 1.4 A datasheet rated current, so this I2t is a **stall detector**; winding
  heating is the thermal model's job.
- **i2t_max 30 A²s**: a stall at 6.5 A trips in 30 / (6.5² − 3.5²) = 1.0 s; half re-arm after 15 / 3.5² = 1.2 s at 0 A.
- **R 1.41 Ω**: 12 V / 8.5 A datasheet stall.
- **A separate 555 suite instead of editing the 520 one:** the 520 suite stays a regression contract for the old motor
  (its pinned checks stay meaningful), and the 555 file states every re-derived expectation.

## Evidence
- **Not recorded yet.** `install.sh` says "STAGED ONLY: nobody has run this yet". Its gate runs `test_board_mode.py`
  (520) and `test_board_mode_555.py` and prints OK/FAILED. The docstring's figures (e.g. locked wheel trips I2t in
  ~1.1 s; a 25° climb + 60 s hold at 16.307 kg does not latch the 555 profile but latches the 520 FW_CFG) come from the
  helper's development runs, and no log of them is stored.
- The PROGRESS_LOG 04:04 entry expected the helper's report at ~05:30.

## Side effects and risks
- **The 555 thermal constants (rth / cth) are still the 520-can placeholders,** pessimistic for the larger 555 can. A
  25° hold at 3.2 A reaches `motor_t_stop` after ~2 min (code comment). Slope holds longer than that in `safety:=true`
  runs will stop on temperature.
- **Assumed numbers must not go to the real firmware** before a 555 bench test (locked rotor, slope-hold current,
  winding temperature rise). DEFERRED.md already lists the bench test. The code says this explicitly.
- **Inconsistent fixture mass:** the 555 suite uses 15.677 kg (xacro default) while change 12 makes 16.307 kg the spawn
  default.
- **Interplay with change 16:** the earlier version of this suite expected the BRAKE creep speed to fail (a "real"
  model bug). With change 16 those cases now pass ("Former expected failures … pass since the 25 Dec Motor.passive fix").
  So the 555 suite only passes **together with** change 16; installing one without the other will fail the gate.

## How to roll back
`codefix_staged/install.sh --rollback`. Without the profile (`motor_variant` empty and unknown in `motor_model.yaml`),
the board falls back to `FW_CFG`.
