# R1 findings for Paper B (`motor_agnostic_rl`): fastsim lite, held-out motors, 25 Dec 2026 ~00:10

**Setup.** Held-out seed 20261225, 1000 paired episodes per motor case. One batch per case; the rng draws do not depend
on the motor or the policy, so scenario k is the same everywhere. The 8 cases use exact `motor_model.yaml` constants
and the VNH5019 driver: GM37-555 250 rpm (sim default, OUTSIDE the training range), GM37 160 rpm, GA37 200 rpm,
520 200 rpm, 520 330 rpm, 330 rpm eta 0.6, 107 rpm enc, plus the 330 rpm with an L298N. Grip, payload, eta x0.8-1.4,
rolling resistance, SoC, latency and noise DR all stay on. Statistics: Wilson 95 % CI; exact McNemar on the pairs.
Per-episode data: `heldout_{slope,slip}_<policy>.csv`; summaries: `heldout_{slope,slip}_summary.json`.

## 1. On strong motors, RL is no better than a motor-aware rule (slope)
On the three 555 motors, PPO succeeds 99.9 %, and so does every motor-aware scripted rule (100 %). The fixed ~4 deg
heuristic gets 82-84 % (p < 1e-45 vs PPO).
**For B-C2 / B-C3:** the GM37 result is a valid zero-shot transfer outside the training range. But "beats scripted
control" holds only against the untuned heuristic. Once the rule knows the motor, there is no gap left on strong
motors. Say this; do not claim an RL advantage there.

## 2. On weak motors the tuned scripted rule beats PPO (slope)
The tuned rule's config (factor, rolling-resistance subtraction, speed choice) is chosen per motor on a separate
validation seed (777, 300 episodes, 16 configs). Held-out success, PPO best (main run, update 400) vs tuned rule:

| motor | PPO | tuned rule (p) |
|---|---|---|
| 520 200 rpm | 19.1 % | 35.5 % (p 8e-50) |
| 330 rpm | 4.0 % | 11.1 % (p 8e-22) |
| 330 rpm eta 0.6 | 48.0 % | 70.2 % (p 3e-67) |
| 107 rpm enc | 73.3 % | 95.0 % (p 1e-65) |

The plan's untuned motor-aware rule (0.8 x climb limit, fixed 0.3 m/s) is too conservative: 17 / 5 / 48 / 46 %.
**For B-C2:** as written ("generalist beats the scripted heuristic on every feasible motor"), B-C2 is FALSE for slope
on the 520 motors once the baseline is tuned fairly. Report both baselines. B-C2 can only be claimed against the
untuned rule, or must be narrowed to "matches strong motors, trails a motor-tuned rule on weak ones". The 330 rpm
motor is near-infeasible for this task under every policy (at most 11 %): that is a physical limit.

## 3. On slip, PPO clearly beats the (untuned) heuristic
PPO vs heuristic success: 520 200 rpm 97.0 vs 64.4 %; 330 rpm 81.9 vs 47.5 %; 330 rpm eta 0.6 100 vs 89.3 %;
107 enc 100 vs 85.3 %; 330 + L298N 72.9 vs 39.2 % (all p < 1e-30). On the three 555 motors: 100 vs 99.3-99.7 %.
**For B-C2:** supported for slip on every motor, including the held-out GM37. Caveat: no motor-aware or tuned slip
heuristic exists yet, so the slip win is against an untuned rule. A reviewer will ask for one.

## 4. Return does not track success: select checkpoints by success
On laptop 2's slope run (one curve, eval seed 12345), eval success peaked at 61.3 % at update 80 and fell to 35 % at
update 1600 (52M steps). Eval return stayed at 18-20 the whole time; the best return, 19.90, came at update 720 with
49.6 % success. Partial climbs that time out earn almost the same height reward as finishing.
Held-out, the return-selected update 720 beats the latest update 1600 on every motor (107 enc 68.8 vs 41.2 %,
330 eta 0.6 45.9 vs 33.6 %, GM37 100 vs 95.4 %).
The success-selected update-80 checkpoint no longer exists: it was trained on the main laptop, and best.pt was
overwritten by later return improvements. From now on, every eval checkpoint is kept, and the choice uses
`select_ckpt.py`, by validation success. **For the paper:** this is a reward-design finding. The height reward plus a
terminal bonus under-weights finishing. Either make the reward sharper at the goal, or report success-selected
checkpoints. Stop slope training at about 25M steps.

## 5. Seed sensitivity, through the steering gate
Validation success (eval seed 12345):

| seed | config | best validation success |
|---|---|---|
| s0 | original 555 range | 61 % (update 80) |
| s1 | GM37-centred 555 | 18.8 % (update 760); held out: GM37 36 %, 107 enc 22 % |
| s2 | GM37-centred 555 | 63 % at 5M steps, run still in progress |
| s3 | with opt-in action smoothing 0.7 | queued after s2 |

The s1 policy sat for about 13M steps at "not moving". Its jittery vy / wz commands kept the swerve driver's common
steering gate closed (any module > 0.3 rad off target means all wheels get 0), so the robot never moved and PPO got no
climb signal. It recovered late.
**For B1:** report all seeds (mean, bootstrap CI, IQM), not the best one. 1 of 3 seeds failing is part of the result.
It is an interaction between the cmd_vel action interface and the real driver's gate, not a bug in the sim. s3 tests
whether smoothing the actions removes it.

## Not done / deferred
- Per-motor specialists (B2): deferred, so B-C1 is untested.
- A slip motor-aware baseline.
- s2 and s3 held-out rows: they are added automatically to `heldout_slope_summary.json` when those runs finish.
- s0 and s1-s3 use different m555 training ranges, so they are not identical replicates.
- All results are fastsim lite only (quasi-static pitch / roll, no collisions); no MuJoCo or Gazebo transfer yet (B5).
