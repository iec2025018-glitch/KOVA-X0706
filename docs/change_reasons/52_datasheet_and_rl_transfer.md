# 52: Stepper datasheet check and RL transfer test (no code or default changed)

- **Why:** the user asked for stepper figures from a real datasheet and whether the MuJoCo RL policy transfers to Yosemite.
- **Done:** StepperOnline 17HS19-2004S1 datasheet compared with sim/firmware assumptions; chain-drive search (none);
  policy mt_plate_s3 scored on fresh MuJoCo episodes and in three Gazebo kerb trials.
- **Found:** datasheet has no torque-speed curve or vibration figure; RL is worse than scripted on stuck wheels in
  MuJoCo; in Gazebo it failed the 40 mm kerb (0 of 5), and stuck_escape reports success without progress.
- **Changed:** documents only. Report: docs/STEPPER_DATASHEET_RL_TRANSFER_20261231.md.
