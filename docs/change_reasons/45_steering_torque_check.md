# 45: Steering torque check (PR42HS40-1504, 3:1)

- **When:** 31 Dec 2026.
- **Why:** the steering motors had never been sized against the torque needed to turn a loaded wheel.
- **What changed:** analysis only: `STEER_TORQUE_20261231.md` and `masqiller_tests/steer_torque/`. No sim, firmware or default changed.
- **Result:** 3:1 at 1.0 A RMS is not enough (margin 0.6-1.0 in realistic hard cases). Recommended: 5:1 or more and 1.2-1.4 A RMS, then bench test.
- **Also found:** the default sim's 1.2 N m steering limit is optimistic; the firmware guide (1.0 A) and stepper_model.yaml (1.2 A) disagree on current.
