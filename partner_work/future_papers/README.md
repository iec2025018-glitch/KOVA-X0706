# Future paper problem statements

Six problems this project can answer. No topic is an easy acceptance at a big conference: what decides it is a clear
question, enough trials, fair baselines and, for the main robotics venues, real-robot tests.

| # | Problem | Simulation only? | Realistic venue | Priority |
|---|---|---|---|---|
| 1 | When is changing shape worth it? | Yes for a workshop; real tests for more | IROS 2027 (deadline 1 Mar 2027), RA-L | First |
| 2 | How narrow can a rover safely be on this surface? | Yes, for a first version | RA-L, or part of 1 | Second |
| 3 | Why do two simulators disagree about the same kerb? | Yes | Simulation or sim-to-real workshop | Second |
| 4 | Does looking ahead still help when the camera is wrong? | Yes | IROS or a field-robotics workshop | Third |
| 5 | Does RL beat a well-tuned rule? | Yes | Robot-learning workshop | Third |
| 6 | Should RL train with the robot's own safety limit? | Yes | Robot-learning workshop | After the `mt_tilt28` run |

Deadlines come from the project's `LIT_CHECK.md` and `PLAN.md`. Check the official sites.

## 1. When is changing shape worth it?
- **Gap:** planning footprint and height with an energy cost exists (Reid et al. 2020). No work was found on a swerve
  rover that chooses width and height from a map and measures when the change pays off.
- **Have:** looking ahead finished 2 of 2 runs, reacting late 1 of 2, fixed shape 0 of 2; about 0.015, 0.026 and 0.097 Wh/m.
- **Need:** at least 20 random courses per mode, including courses that do not need any shape change.
- **Weak point:** the present course was built to need shape change. Reviewers will notice.

## 2. How narrow can a rover safely be on this surface?
- **Gap:** past a certain width the wheels slide before the rover tips, so more width gives nothing. That width depends
  on grip, and the controller does not measure grip.
- **Have:** calculated crossover track, lift 0: 446 mm on asphalt, 356 mm on packed dirt, 266 mm on grass.
- **Need:** a way to measure grip while driving, then a test against fixed widths on six surfaces.
- **Weak point:** the grip values come from literature, not from this rover.

## 3. Why do two simulators disagree about the same kerb?
- **Gap:** small wheels on sharp edges depend heavily on the contact model, and policies are trained on it.
- **Have:** in MuJoCo the `mt` policy climbs 1 of 100 kerbs at 40 mm; some Gazebo logs report it crossing 40 and 60 mm.
- **Need:** the same kerb, speed, grip and motor in both, sweeping contact stiffness, friction and edge shape.
- **Weak point:** without one real kerb test it shows a difference, not which simulator is right.

## 4. Does looking ahead still help when the camera is wrong?
- **Gap:** map-free control can beat map-based control when grass hides obstacles (Cihala et al. 2026, tracked robots).
  Not found for width and height.
- **Have:** camera-freeze, double-noise and tall-grass tests in Gazebo.
- **Need:** look-ahead against reactive control at several levels of noise, dropout and grass, 20 runs each.
- **Weak point:** a crowded area.

## 5. Does RL beat a well-tuned rule?
- **Gap:** RL papers often compare with an untuned controller.
- **Have:** 1000 paired episodes per motor. On slopes, a rule tuned per motor beats RL on weak motors (107 rpm: 95 %
  against 73 %) and equals it on strong ones.
- **Need:** a tuned baseline for the slip task too, and at least 5 training seeds.
- **Weak point:** partly a negative result. Workshops suit it better than main conferences.

## 6. Should RL train with the robot's own safety limit?
- **Gap:** a policy may be trained with looser limits than the robot enforces.
- **Have:** policies trained at 35 deg pass the robot's 28 deg limit in 43 to 48 % of side-slope tests.
- **Need:** `mt_tilt28` (training now) against the same setup at 35 deg, 3 to 5 seeds each.
- **Weak point:** the result does not exist yet. `mt_fixtip` continued from `mt`, so they are not two seeds.
