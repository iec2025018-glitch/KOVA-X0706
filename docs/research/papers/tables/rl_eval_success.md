# fastsim RL evaluation: success with 95 % Wilson intervals (SIMULATION)

| task | policy | motor | n | successes | success | ci95_lo | ci95_hi |
|---|---|---|---|---|---|---|---|
| slip | zero action | all | 240 | 0 | 0.0 | 0.0 | 0.016 |
| slip | zero action | m330 | 80 | 0 | 0.0 | 0.0 | 0.046 |
| slip | zero action | m107enc | 80 | 0 | 0.0 | 0.0 | 0.046 |
| slip | zero action | m555 | 80 | 0 | 0.0 | 0.0 | 0.046 |
| slip | scripted heuristic | all | 240 | 182 | 0.758 | 0.7 | 0.808 |
| slip | scripted heuristic | m330 | 80 | 40 | 0.5 | 0.393 | 0.607 |
| slip | scripted heuristic | m107enc | 80 | 69 | 0.863 | 0.77 | 0.921 |
| slip | scripted heuristic | m555 | 80 | 73 | 0.912 | 0.83 | 0.957 |
| slip | PPO (update 520, 17.0M steps) | all | 240 | 225 | 0.938 | 0.899 | 0.962 |
| slip | PPO (update 520, 17.0M steps) | m330 | 80 | 65 | 0.812 | 0.713 | 0.883 |
| slip | PPO (update 520, 17.0M steps) | m107enc | 80 | 80 | 1.0 | 0.954 | 1.0 |
| slip | PPO (update 520, 17.0M steps) | m555 | 80 | 80 | 1.0 | 0.954 | 1.0 |
| slope | zero action | all | 240 | 0 | 0.0 | 0.0 | 0.016 |
| slope | zero action | m330 | 80 | 0 | 0.0 | 0.0 | 0.046 |
| slope | zero action | m107enc | 80 | 0 | 0.0 | 0.0 | 0.046 |
| slope | zero action | m555 | 80 | 0 | 0.0 | 0.0 | 0.046 |
| slope | zero action | all, grade 3-6 deg | 82 | 0 | 0.0 | 0.0 | 0.045 |
| slope | zero action | all, grade 6-9 deg | 68 | 0 | 0.0 | 0.0 | 0.053 |
| slope | zero action | all, grade 9-12 deg | 90 | 0 | 0.0 | 0.0 | 0.041 |
| slope | scripted heuristic | all | 240 | 104 | 0.433 | 0.372 | 0.497 |
| slope | scripted heuristic | m330 | 80 | 4 | 0.05 | 0.02 | 0.122 |
| slope | scripted heuristic | m107enc | 80 | 49 | 0.613 | 0.503 | 0.712 |
| slope | scripted heuristic | m555 | 80 | 51 | 0.637 | 0.528 | 0.734 |
| slope | scripted heuristic | all, grade 3-6 deg | 82 | 56 | 0.683 | 0.576 | 0.774 |
| slope | scripted heuristic | all, grade 6-9 deg | 68 | 43 | 0.632 | 0.514 | 0.737 |
| slope | scripted heuristic | all, grade 9-12 deg | 90 | 5 | 0.056 | 0.024 | 0.124 |
| slope | PPO (update 400, 13.1M steps) | all | 240 | 126 | 0.525 | 0.462 | 0.587 |
| slope | PPO (update 400, 13.1M steps) | m330 | 80 | 3 | 0.037 | 0.013 | 0.105 |
| slope | PPO (update 400, 13.1M steps) | m107enc | 80 | 50 | 0.625 | 0.515 | 0.723 |
| slope | PPO (update 400, 13.1M steps) | m555 | 80 | 73 | 0.912 | 0.83 | 0.957 |
| slope | PPO (update 400, 13.1M steps) | all, grade 3-6 deg | 82 | 49 | 0.598 | 0.489 | 0.697 |
| slope | PPO (update 400, 13.1M steps) | all, grade 6-9 deg | 68 | 42 | 0.618 | 0.499 | 0.724 |
| slope | PPO (update 400, 13.1M steps) | all, grade 9-12 deg | 90 | 35 | 0.389 | 0.295 | 0.492 |

- Source: fastsim/rl/{slip,slope}_eval.csv (last row) and *_baseline.json, 24 Dec 2026 ~21:15.
- Fixed-seed DR scenario set (seed 12345), 240 episodes, motor classes cycled (80 each), one training seed.
- 555 class here = rl_envs.motor_spec 150-220 rpm, 3.3-8 kg.cm: NOT the GM37-555PM 250 rpm now in the yaml (19.3 kg.cm, outside the training range).
- Slope training continued on the second laptop (peak 47.5 % at ~25M steps, then declined to 35 % by 51M per PROGRESS_LOG 22:01); those evals are not in these files. Rows here are the local CSV only.
- Episode counts are success fraction x n, rounded (fractions are exact multiples of 1/n).
