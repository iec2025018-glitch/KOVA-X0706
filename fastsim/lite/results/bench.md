# masqiller lite benchmark

CPU: x86_64, 12 cores; Python 3.14.4; numpy 2.3.5; one process, BLAS threads = 1. dt = 0.01 s physics.
Machine load during the run (1-min load average): 5.5 (other agents were running Gazebo).

| what | N envs | steps/s (batched) | env-steps/s | real-time multiple (sum over envs) |
|---|---|---|---|---|
| physics, flat, passes=1 | 1 | 1787 | 1787 | 18x |
| physics, flat, passes=1 | 64 | 1311 | 83934 | 839x |
| physics, flat, passes=1 | 1024 | 311 | 318694 | 3187x |
| physics, flat, passes=2 | 1 | 1543 | 1543 | 15x |
| physics, flat, passes=2 | 64 | 1022 | 65413 | 654x |
| physics, flat, passes=2 | 1024 | 241 | 246593 | 2466x |
| physics, slope board, passes=2 | 1 | 1254 | 1254 | 13x |
| physics, slope board, passes=2 | 64 | 1083 | 69339 | 693x |
| physics, slope board, passes=2 | 1024 | 237 | 242292 | 2423x |
| physics, Rubicon heightmap 513x513, passes=2 | 1 | 1412 | 1412 | 14x |
| physics, Rubicon heightmap 513x513, passes=2 | 64 | 1025 | 65602 | 656x |
| physics, Rubicon heightmap 513x513, passes=2 | 1024 | 251 | 256659 | 2567x |
| SlopeClimbEnv.step (20 Hz, 5 substeps, DR on) | 1 | 350 | 350 | 17x |
| SlopeClimbEnv.step (20 Hz, 5 substeps, DR on) | 64 | 257 | 16469 | 823x |
| SlopeClimbEnv.step (20 Hz, 5 substeps, DR on) | 1024 | 63 | 64786 | 3239x |
| physics, flat, passes=1, 4 processes x N | 1024 | 273 | 1117384 | 11174x |

Gazebo Sim 10 / DART, one robot, same laptop: ~0.4-0.5x real time -> lite is about 40x (N=1) to 24831x (N=1024) faster.
