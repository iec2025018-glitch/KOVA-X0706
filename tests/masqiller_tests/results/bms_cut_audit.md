# BMS-cut audit and motor_model current-clamp review (11 Dec 2026, ~13:20–14:00)

Background: before the 13:12 fix, `motor_model.py` could compute phantom wheel currents (terminal voltage far above the
pack) when a wheel turned against its request. About 400 W for 1 s pulled the 3S model under 3.3 V/cell. The BMS latch
then cut every motor for the rest of the sim, and nothing was logged. The bug is in every motor_model version
used today (`pre_ratio` … `pre_mix3`: the same `self.i = clip(i, ±ilim)` line). The yaml has used VNH5019 (12 A limit)
and the LiPo pack since before 02:32.

## 1. Clamp review (physics)

* **The clamp is correct, and it keeps real plugging current.** `i ∈ [i_rm, i_fm]`, with `i_fm = (V − Ko·w)/R` and
  `i_rm = (−V − Ko·w)/R` (direction frame), is exactly the set of currents an H-bridge can drive: terminal voltage
  |Ko·w + i·R| ≤ V. When the wheel is back-driven against the request (w < 0), the upper bound is (V + Ko|w|)/R > V/R,
  capped at the driver limit. Plugging up to (V+E)/R is therefore allowed. Only currents that would need more than the
  pack voltage are removed. A wheel-speed spike can only move the bound for that one 10 ms sample. Power then stays
  ≤ V·i, and a cut needs the pack under cut-off for 1 s, so a spike cannot trip it.
* **Battery current = duty·i is right for the default configuration.** p_batt = (Ko·w + i·R)·i / η_d, which equals
  V·duty·i / η_d. Plugging draws from the pack; regeneration gives 0 (regen: false).
  **Fixed (installed):** the fixed driver/brush drop (`driver_drop_v` + `brush_drop_v`) was left out of the battery
  power. It is now added as (drop + vb)·|i|. This is 0 for the VNH5019 preset and every datasheet variant, so the
  default model is bit-identical (test D passes). With L298N the battery draw was ~1.9 V × |I| too low (~15 %).
* **Found, NOT installed (needs a decision):** the older torque clip before the current formula,
  `tau ∈ [Ko(i_rm − fr), Ko·η(i_fm − fr)]`, uses the forward-motoring conversion in every quadrant:
  * back-driven (plugging): it caps the current at about η²·i_fm (≈ 0.09 × the real (V+Ko|w|)/R);
  * regenerative braking: it caps it at about η·i_rm.
  This is a pre-existing under-count of current, not something the 13:12 clamp removes. Removing the clip (the new
  current clamp already covers it, and is identical in the motoring quadrants) is in
  `results/motor_model.py.proposed_plugging`. It changes only the current and battery draw, not the wheel dynamics.
  Replays of the dev2 and ramp2 bags show no battery-level difference (vmin / i_max identical). It breaks
  test_board_mode D (bit-identity against pre_brake: the reversal in the script plugs) and H (the 1 mV terminal check
  then reads 25 mV because R(T) heats after the current). So it needs your approval plus a test update.
* Not changed (dynamics, out of scope): `tau_av` uses the motoring η in all quadrants, and the brake path has no η
  (documented as conservative).

## 2. Cut / LV warnings (installed)

`warn_battery()` runs after each battery step and warns once each, with `get_logger().warning`:
* `battery LV: pack X V < cut-off Y V …` the first time the pack is under the cut-off (or SoC 0);
* `BMS CUT latched: every motor / load at 0 V …` when the latch sets.

Both lines include t, V, I, SoC, the load split, w_meas, req, cmd, i_motor, per-wheel p_batt and board_mode. This was
verified offline: both fire once, in order. The file was installed atomically with the exec bit kept (`-rwxrwxr-x`).
Backup: `results/motor_model.py.pre_bmswarn`. Tests: test_board_mode 19/19, test_safety_core 15/15. Sims started
before 13:21 do not have the warnings; those started after 13:12 already have the clamp (gate_rubicon1_slope_eta06,
LB drive2).

## 3. Audit

How each run was checked:
1. Recorded `bms_cut` / `v_batt` (slip jsonl, reconfig traces, `/motor_model/state` in the loc bags).
2. Recorded battery current. A cut makes `/battery_state` current 0 for the rest of the sim, and slope ladders
   run every angle in one sim, so current at later angles proves there was no cut before them.
3. Powered motion after the event. With V = 0 the model allows only load-assisted (downhill) motion, so uphill,
   flat or spin motion afterwards rules out a cut.
4. Offline replay (`results/bms_cut_audit_replay.py`; bag state summary `results/bms_cut_audit_bagstate.py`: full node, old vs new model).
   * It reproduced ramp2 exactly with the old model: vmin 11.25 V and i_max 7.17 A, recorded 11.25 V / 7.18 A.
   * It reproduced dev2 with the new model: 11.66 V / 9.13 A, recorded 11.64 V / 9.21 A.
   * With the old model it invents a phantom on dev2 (47.9 A, 9.39 V for under 1 s). That happens because requests
     are only in the 10 Hz state, and the recorded run shows none.
   * So replay is only a pessimistic bound. None of the runs without battery state has joint data anyway: the gates,
     ramp1 and fastsim have no `/joint_states` record.

| Run (start) | Affected? | Evidence | Conclusions that change | Re-run? |
|---|---|---|---|---|
| Slope ladders: m200/m107/m330/m330e (10 Dec), m330_v2/e_v2, l298_×4, vnh_×4 (00:10–01:44), ka_vnh_330rpm (12:30), sysid_truth (10:23) | **no** | mean battery current 2.4–5.9 A at every angle through the last (15/25°); a cut would read 0 for all later angles | none. **The slope-limit validation in `planning/slope_limits/README.md` stands** | no |
| regress vc (03:35, 05:08, 06:22, 10:43) | no | slope stage reports 5.6–5.7 A battery current; wind-drive 1.1 m | none | no |
| slip v330/v330s/v330L/v06 (01:24–02:54) | no | 7135 recorded state samples, all `bms_cut: false` | none | no |
| loc dev2, dev3, ramp2, ramp3 (11:33–13:11) | no | bags: vmin 11.20–11.68 V, never under cut-off, no cut | none | no |
| loc dev1 (05:51) | no | square + fig8 completed at the commanded 0.35 m/s to the end (GT) | none | no |
| **loc ramp1 (08:13), 10° stall** | **no (cut not needed and not indicated)** | it reached the ramp at speed and stalled at ~0.2 m up. The cut-free ladder stalls at the same 0.199 m at 10° (5.78 A recorded). 10° is above the 4° η 0.297 hold limit | none: the stall is the motor | no (ramp2/3 replace it) |
| **gate_rubicon1_motor η 0.297 (10:04), 3/10** | **no** | after the goal-4 stall in the dip, goal 5 moved the robot *uphill* (GT z 3.759→3.771 m, pitch 0.5→5.4°, 0.3 m in y), and goals 6–7 kept moving. That is impossible at 0 V | none: "route beyond η 0.297" stands | no |
| gate_rubicon1_motor06 η 0.6 (11:50), roll-back on ~14° | **unknown** | no battery record. The only motion was downhill (z −4 cm), which a cut robot can also do (gravity plus a reverse request) | the slope README's "Nav2 η 0.6 rolled back on 14°" is consistent but unverified. The limit itself rests on the cut-free ladders (η 0.6: 10° slow, 15° stall) | optional; gate_rubicon1_slope_eta06 (13:16, clamp on) covers the η 0.6 Rubicon case |
| gate_yos_road_motor (11:25) | no | 7/7 goals succeeded | none | no |
| gate_yosemite_gentle_motor (07:35) | no | 12 m driven; ended within 15 cm of the ideal-motor run's end point | none | no |
| reconfig probe3 m330 (side20_home, side15_narrow, gap560, slope5) and mix2 | **yes (known)** | traces `bms_cut=True` from the first sample. mix2: no motion after 6.8 s in row 1, then 0 in every row | already handled | probe4 + mix3 queued (rerun4.sh) |
| **reconfig probe1 m330 rows gap560_w-090, slope5_h0 (06:13)** | **yes (likely, new)** | the same pattern as probe3, on the same motor_model node after the tipped side rows: gap560 x_end −0.003 (η 0.6: 2.68 m), slope5 0.144 m (η 0.6: 2.33). The earlier probe.csv block (Wi-Fi-invalid run) shows it too | those two m330 probe1 rows are invalid. step_climb_max (from the step rows, before the cut) is unaffected | covered by probe4 (same trials) |
| reconfig mix1 (08:36) | no | every row (`_1` traces) moves until its last sample; row 4 drove 5.19 m | none | no (mix3 supersedes) |
| **fastsim rough Rubicon gz (04:36)** | **yes (likely, new)** | after the first 0.81 m forward segment, powered commands gave ~0: crab 0.006 m, spin 0.6 rad/s → −0.7° yaw (lite +71°), arc 0.005 m, crab 0.009 m. The only motion was a reverse leg downhill (0.23 m, z −2.4 cm), which is the dead-drive signature. η 0.297 on rock could explain some of it, but not a zero-yaw spin | `fastsim/lite/results/rough_compare.md` (gz vs lite path 1.20/1.95 m, errors) is invalid after t = 5 s, so lite-vs-gz rough validation for RL is unproven | **yes**, ~1 min of sim (`fastsim/gz/run_rough.sh`, now with clamp + warning) |
| spin_gate (10:02) | **unknown (suspicious)** | no battery record. t80 null and sat 1.0–1.5 s of 1.5 s in all 4 spins of both modes, with fight 0. Slow gz steering (~2.2 s settle) may explain t80 alone | the per-module vs common gate A/B is unconfirmed | yes, cheap (spin_gate.sh, ~3 min) |
| load_balancing drive (08:53) | no | every non-tipped case drove its full 1.1–1.2 m (rocks 0.98) after the tipped narrow cases | none | no (drive2 at 13:13 runs with the clamp) |
| imu_check diagnose/gz/kinematic (06:16–06:45) | no | all three finished the profile through the final spin (−114° yaw in the last 8 s) | none | no |
| safety tests (12:39) | no | T4 measured a 1.148 A stall after T1/T2/T5. T3 restarts motor_model with its own pack (cut 2.9 V), and the supervisor stopped at 3.28 V/cell | none | no |
| soil B (08:25) | no | wheels turn again in the rows after the wr = 0 rows; the strip test after the dp rows advanced 0.3 m | none | no |
| motor_diag (00:09) | no | i_motor ≤ 0.92 A, wheel load ≤ 3.9 A | none | no |
| rq2_pilot, steer_encoders, stab101, fault_tolerant_3wheel | n/a | rq2: only ideal-motor rows ran. steer_encoders and stab101 (d1, tilt) ran without motor_model. 3-wheel and stab101 dyn have not run yet (they will get the fixed model) | none | no |

Not assessed, no motion-dependent conclusion: safety dashboard check (06:30), and the first gate_rubicon1_motor
attempt (08:25: Nav2 never came up, no result).

## Recommendations
1. Re-run `fastsim/gz/run_rough.sh` plus `rough_compare.py` before the lite sim is trusted for RL on rough terrain.
2. Re-run `spin_gate.sh` (cheap).
3. Optionally treat the η 0.6 Rubicon roll-back as unverified until gate_rubicon1_slope_eta06 or a re-run confirms it.
4. Decide on `motor_model.py.proposed_plugging` (plugging current under-count). If accepted, test D/H need updating.
5. Future runs: grep logs for `BMS CUT` / `battery LV`.
