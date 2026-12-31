# 51: Command tracking test (31 Dec 2026)

- **Why:** to check that commanded width, lift, steering and wheel speed are actually attained, and to write down who
  commands what.
- **What changed:** test scripts only (`masqiller_tests/cmd_tracking/`). No robot code, launch or default changed.
- **Result:** attained in sim in all tested conditions; the sim is stronger than the planned hardware in places and
  most actuator models are opt-in. Details and the command chain: `tests/masqiller_tests/cmd_tracking/REPORT.md`.
