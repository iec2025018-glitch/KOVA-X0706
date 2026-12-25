# Yosemite RL trial videos (auto-collected 25 Dec 07:14)

Each row: run tag, controller/policy, section, result line from the trial's result.txt. 'fix' runs use the 05:45 success-rule fix (change_reasons/32); runs before it judged RL on the wrong test.

| Video | Policy | Section | Result | RL starts/ok/fail |
|---|---|---|---|---|
| [steps_base_rec3](steps_base_rec3.mp4) | npz none | steps | PASS=0  max u 25.699 (pass at 31.8), sim s from start to pass: never | start 0 ok 0 fail 0  |
| [steps_cpu_fix_rec2](steps_cpu_fix_rec2.mp4) | best_policy.npz | steps | PASS=0  max u 28.383 (pass at 31.8), sim s from start to pass: never | start 5 ok 2 fail 3  |
| [steps_gpu_fix_rec](steps_gpu_fix_rec.mp4) | deploy_0445.npz | steps | PASS=0  max u 27.618 (pass at 31.8), sim s from start to pass: never | start 5 ok 0 fail 5  |
| [steps_cpu_fix_rec](steps_cpu_fix_rec.mp4) | best_policy.npz | steps | PASS=0  max u 28.12 (pass at 31.8), sim s from start to pass: never | start 3 ok 2 fail 1  |
| [rocks_gpu_final_rec](rocks_gpu_final_rec.mp4) | deploy_0445.npz | rocks | PASS=1  max u 12.13 (pass at 11.0), sim s from start to pass: 10.2 | start 0 ok 0 fail 0  |
| [steps_cpu_final_rec2](steps_cpu_final_rec2.mp4) | best_policy.npz | steps | PASS=0  max u 29.82 (pass at 31.8), sim s from start to pass: never | start 5 ok 2 fail 3  |
| [steps_gpu_final_rec](steps_gpu_final_rec.mp4) | deploy_0445.npz | steps | PASS=0  max u 27.689 (pass at 31.8), sim s from start to pass: never | start 5 ok 0 fail 5  |
| [steps_cpu_final_rec](steps_cpu_final_rec.mp4) | best_policy.npz | steps | PASS=0  max u 31.254 (pass at 31.8), sim s from start to pass: never | start 5 ok 0 fail 5  |
| [rec_test_steps_base](rec_test_steps_base.mp4) | npz none | steps | PASS=0  max u 25.701 (pass at 31.8), sim s from start to pass: never | start 0 ok 0 fail 0  |
| [rec_test_base](rec_test_base.mp4) | npz none | rocks | PASS=1  max u 12.407 (pass at 11.0), sim s from start to pass: 10.8 | start 0 ok 0 fail 0  |
