# 12: The sim spawns the 16.31 kg robot (electronics arg) and slip odometry uses 40 N per wheel (risk suite m3 + m4)

| | |
|---|---|
| Component | `swerve_sim_env/launch/spawn_masqiller.launch.py` (new `electronics` launch arg, passed to xacro); `masqiller_localization/scripts/slip_odometry.py` (`wheel_fz`); `swerve_sim_env/config/masqiller_models/grip_presets.yaml` (header comment only) |
| When | Staged 25 Dec 04:06 |
| Status | **Staged, not live** (`~/swerve_metrics/masqiller_tests/results/codefix_staged/`). Planned: installed at 07:17 if gates pass. |
| Backup (after install) | `codefix_staged/backup/<path>.pre_codefix`; `install.sh --rollback` restores them |

## Symptom
- **m3** (risk suite): `spawn_masqiller` does not set `electronics`, so the sim robot is **15.68 kg** (CAD + 555 motor
  carriers). The 555 nav/slope overlays assume **16.307 kg** (with electronics + large pack). Offline: 520 14.957 kg,
  555 15.677 kg, 555 + electronics 16.307 kg.
- **m4**: `slip_odometry` `wheel_fz` 36.7 N corresponds to 14.96 kg. At 16.31 kg the static load is 40.0 N, so the
  model was 9 % low. The `grip_presets.yaml` value had already been changed to 40.0 N at 22:39 (PROGRESS_LOG), but its
  header comment still said ~36.7 N.

## Root cause
The motor switch to the GM37-555 (24 Dec 22:18) and the mass constants were updated in different places at different
times. The launch file never passed the xacro `electronics` arg, so it always took the xacro default `false`.

## What was changed (staged diffs vs live)
- `spawn_masqiller.launch.py` (+8/−1, 2 hunks): `DeclareLaunchArgument('electronics', default=$MASQILLER_ELECTRONICS
  or 'true')`, passed in the xacro mappings. A note `electronics <value>` is added to the spawn notes.
- `slip_odometry.py`: `wheel_fz=36.7` → `40.0` (16.31 kg × 9.81 / 4).
- `grip_presets.yaml`: comment "~36.7 N per wheel" → "~40 N per wheel" (no value change).

## Why this way
- **One mass everywhere.** The overlays, the slope limits, the grip preset and slip odometry were all derived for
  16.31 kg, which is the robot as it will be built (LiPo + Jetson + Teensy + 2 × VNH5019). The spawned body was the odd
  one out. The tip and lean model is built at runtime from `/robot_description` (risk suite m3), so it follows
  automatically.
- **Default `true`, with an env switch.** `MASQILLER_ELECTRONICS=false` or `electronics:=false` restores the
  pre-fix robot, so older runs can be reproduced exactly.
- **Alternative: lower the overlays to 15.68 kg.** That would make the sim robot lighter than the real one and
  optimistic on climbs and slip. *(Reasoning for this document.)*

## Evidence
- `install.sh` test (not yet run): the xacro mass with `electronics` true / false must be 16.307 / 15.677 kg ± 5 g, and
  `slip_odometry.py --selftest` must print SELFTEST PASS.
- No sim run with the 16.31 kg robot is recorded.

## Side effects and risks
- **This changes the robot every later sim uses: +0.63 kg (+4 %).** All the evidence in this folder (R1–R10, Y4–Y6, L1,
  L2, h1–h3) was gathered at 15.68 kg. After install, the 07:17 combined Yosemite test will be the **first** run at
  16.31 kg. Expected effects (physical reasoning, not measured): slightly lower climb speed at the motor limit, about
  4 % higher wheel load and so more traction in the WheelSlip model, a ~1° change in tip angles (m3: the mass change moved
  tip angles ≤ 1.05°), and slightly higher current and battery drain.
- `test_board_mode_555.py` (change 15) deliberately keeps the xacro default (15.677 kg) for its fixture. It does not test
  the 16.31 kg robot.
- **Install conflict:** grass v9 (`grassfix/staged_v9/`) also edits `spawn_masqiller.launch.py` (a `sensor_res` arg)
  and checks for the *current* live md5. The two staged spawn files must be merged before either is installed (see
  file 02, "Install conflict"). The staged spawn file here also carries change 15's `motor_variant` pass-through.

## How to roll back
`codefix_staged/install.sh --rollback`, or just `electronics:=false` / `MASQILLER_ELECTRONICS=false` at launch.
