# PPO vs scripted heuristic, same 240 scenarios (SIMULATION, 1 seed)

| task | motor | ppo | heuristic | diff | p_two_prop |
|---|---|---|---|---|---|
| slip | all | 225/240 | 182/240 | 0.18 | 4.6e-08 |
| slip | m330 | 65/80 | 40/80 | 0.312 | 3.2e-05 |
| slip | m107enc | 80/80 | 69/80 | 0.137 | 0.00059 |
| slip | m555 | 80/80 | 73/80 | 0.088 | 0.0068 |
| slope | all | 126/240 | 104/240 | 0.092 | 0.044 |
| slope | m330 | 3/80 | 4/80 | -0.013 | 0.7 |
| slope | m107enc | 50/80 | 49/80 | 0.012 | 0.87 |
| slope | m555 | 73/80 | 51/80 | 0.275 | 3.1e-05 |

- Unpaired two-proportion z test; the scenarios are paired, so McNemar on per-episode outcomes is the right test once per-episode results are logged (requested in PLAN.md).
- Single training seed: seed-to-seed variance is NOT included. Do not claim significance in the paper from this table alone.
