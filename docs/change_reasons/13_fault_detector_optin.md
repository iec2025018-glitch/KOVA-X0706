# 13: `FAULT_DETECTOR=1` opt-in for start_demo.sh (risk suite f4)

| | |
|---|---|
| Component | `~/swerve_metrics/masqiller_tests/planning/demo/start_demo.sh` |
| When | Staged 25 Dec 04:07 |
| Status | **Staged, not live** (`codefix_staged/`). Planned: installed at 07:17 if gates pass. Default behaviour unchanged. |
| Backup (after install) | `codefix_staged/backup/swerve_metrics/masqiller_tests/planning/demo/start_demo.sh.pre_codefix` |

## Symptom
**f4_wheel_dead** (risk suite): front_left drive motor set free at 50 s, frozen stack, reconf. There was no crash and no
wild motion (lateral 0.14 m, yaw rate 0.28 rad/s), but a 46 s stall at the slope exit. **`wheel_fault` never fires,
because the demo runs without `fault_detector`.**

## Root cause
`fault_detector.py` (free/locked drive motor, stuck steering → `/fault/failed_wheels`, which mission_bt turns into the
`wheel_fault` event: stop, freeze width, speed cap) is a spawn option that start_demo.sh never enabled.

## What was changed
`start_demo.sh` (+9/−2): `FAULT_DETECTOR=1` adds `fault_detector:=true` to the spawn args, and `FAULT_MODE=<mode>`
adds `fault_mode:=<mode>` (the driver's 3-wheel allocation needs `aware`). Both are shown in the start line. Header
comments explain them.

## Why this way
- **Opt-in, default off.** Turning a fault detector on for the exhibition without a validated run could add false
  stops (a false "locked motor" on a hard climb, for example). Opt-in lets it be tested first without touching the
  default path.
- **Alternative: on by default.** Rejected for now, because no run with the detector in the demo stack exists.
  *(The risk suite asked "start fault_detector:=true in the exhibition stack?"; the answer recorded here is "opt-in
  first".)*

## Evidence
- `install.sh` checks `bash -n` only. **No sim run with `FAULT_DETECTOR=1` is recorded.** Whether f4 now produces
  `wheel_fault` is untested.

## Side effects and risks
None when unset. With it set, the false-positive rate is untested. Whether the detector's thresholds were checked
against the 555 motor (default since 24 Dec 22:18) is not recorded.

## How to roll back
Leave `FAULT_DETECTOR` unset, or run `codefix_staged/install.sh --rollback`.
