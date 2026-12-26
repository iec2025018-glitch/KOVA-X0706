# Partner's controller-switch proposal (PR #16), tried in Gazebo, 26 Dec

Real `rl_skill_runner` and `swerve_driver` passthrough, one policy at a time. Skill-level only: no `mission_bt`, so the choosing step was not tested.
Fork plate not solid.

| Test | GPU policy | `mt` (CPU) |
|---|---|---|
| Ditch 80 mm, crossed | 3 of 3 | 3 of 3 |
| Ditch 150 mm, crossed | 0 of 3 (**reports success** all 3 times) | 0 of 3 |
| Stuck wheel, 60 mm pit, escaped | 2 of 2 | 1 of 2 |
| Stuck wheel, 80 mm pit | never got trapped | 0 of 1 |

- **Ditch: no reason to switch.** MuJoCo said 90 against 1; here both policies do the same.
- **Stuck wheel: too few trapped cases to say.** Most drives did not trap the wheel.
- **False success:** the skill judges "crossed the goal line" from odometry. At the 150 mm ditch the rover stays in the ditch (x 0.55 m) while the skill
  reports x 0.90 m. `mt` also reported success twice without the wheel being out. Success should be checked against something other than wheel travel.
- The switch settings were therefore **not** adopted.
