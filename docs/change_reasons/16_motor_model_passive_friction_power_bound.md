# 16: Motor model: Coulomb friction inside the implicit passive step, and battery power ≤ V_pack·|i|

| | |
|---|---|
| Component | `swerve_sim_env/scripts/roboterrain/motor_model.py`: `Motor.passive()` (friction), `_power_heat()` (power bound), `step()` (stores `v_pack`) |
| When | Staged 25 Dec 04:24 |
| Status | **Staged, not live** (`codefix_staged/`). Planned: installed at 07:17 if gates pass. |
| Backup (after install) | `codefix_staged/backup/ros2_ws/src/swerve_sim_env/scripts/roboterrain/motor_model.py.pre_codefix` |

## Symptom
From the m2 findings (change 15):
1. **Passive creep under-predicted.** With the 555 under BRAKE, the model's creep speed above the friction was 0.18 rad/s
   vs 0.41 rad/s from the continuous hand calculation (A, G), and −1.82 vs −2.06 rad/s on 25° (K). That is roll-away
   under-predicted, which is **not conservative** for a safety model.
2. **Infeasible battery power.** In the H sweep with gz-like wheel-speed spikes (±300 rad/s), the terminal voltage
   exceeded the supply by 103 V. That is the same class as the 11 Dec phantom battery load that latched the BMS. Risk:
   a phantom BMS cut during a wheel-speed spike.

## Root cause
1. The implicit step divided by d = 1 + dt(kb + Kb·cv)/J and only **then** subtracted the Coulomb impulse
   f = dt·Kb·I0/J, which in effect multiplies the friction by d. On the 520, d ≈ 1.02, so it did not matter. On the
   555, d = 1.29, so friction was 29 % too strong (code comment, staged diff).
2. The power formula `(Ko·w + i·R)·i + (drop + vb)·|i|` is the motor-side power. When the back-EMF |Ko·w| exceeds what
   the pack can supply (a gz spike), it exceeds what the bridge can draw from the pack.

## What was changed
Staged diff, +27/−4 lines of logic:
- `passive()`, only when `rollback` is on (yaml default `rollback: true`):
  `u = w − dt·τ_L/J; w' = 0 if |u| ≤ f else (u − sign(u)·f)/d`. Stiction holds when friction can cancel the free update
  (from rest: |τ_L| ≤ Kb·I0). With `rollback: false` the old code path runs **bit-identical** (the 520 suite's
  regression contract K).
- `step()` stores the pack voltage `v_pack = V` before the driver drop.
- `_power_heat()`: if `p > v_pack·|i|·(1 + 1e-9)`, then `p = v_pack·|i|`.

## Why this way (physics)
- **Friction belongs inside the implicit equation:**
  J(w' − w)/dt = −τ_L − (kb + Kb·cv)·w' − Kb·I0·sgn. Solving for w' gives exactly the staged form. Its steady state
  equals the continuous result (τ_L − Kb·I0)/(kb + Kb·cv), which the old form did not.
- **Power bound:** an H-bridge's input power is duty × V_pack × i with |duty| ≤ 1, so it can never exceed V_pack·|i|.
  The bound applies only beyond a 1e-9 relative margin, so feasible full-duty samples keep their exact value.
- **Gate by `rollback`:** the rollback feature already changed passive behaviour on 24 Dec. Tying the fix to it keeps
  the "rollback off = old model exactly" promise.

## Evidence
- Per the staged `test_board_mode_555.py` docstring, the former expected failures (A/G/K BRAKE creep) now pass:
  0.41 / −2.06 rad/s, matching the hand calculations, within the 520 suite's tolerances. Battery power on spikes draws
  0 W, and η·p_batt ≤ V_pack·|i| (H).
- **No stored test log and no sim run with this model.** Not recorded.

## Side effects and risks
- **This changes sim physics** in the passive path (BRAKE/DISABLE output modes) for every motor with rollback on. The
  creep is now faster, which is more realistic per the derivation. Runs that rely on the robot holding still in
  BRAKE on a slope (E-stop on a slope, a fault cut) will roll more than before. Normal driving is not touched by this
  hunk. The power clamp touches every sample, but it is active only when p > V_pack·|i|.
- The old 520 results remain reproducible with `rollback: false`.
- Must be installed together with change 15 (the 555 suite expects this behaviour).

## How to roll back
`codefix_staged/install.sh --rollback`, or set `rollback: false` in `motor_model.yaml` (this also turns off the
roll-back feature itself).
