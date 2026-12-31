# m62_lift_new

seg | lift cmd/got mm (FL FR RL RR) | width cmd/got mm (L R) | steer: cmd deg / end err / max err deg, peak rate rad/s, % time effort>=1.19 | wheel: req / motor / got rad/s (mean |.|), % effort>=1.49 | body cmd (vx,vy,wz) / true | base z mm, pitch deg, batt min V, max A
--|--|--|--|--|--|--
settle | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, 12.24, 2.1
lift_up80 | 80 / 80.0 80.0 80.0 80.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | 79, -0.0, 12.18, 3.1
lift_down0 | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, 12.16, 3.1
lift_40 | 40 / 40.0 40.0 40.0 40.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | 39, -0.0, 12.15, 3.2
drive_up | 40 / 40.0 40.0 40.0 40.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 7.50 / 7.50 / 7.50 (per wheel 7.5 7.5 7.5 7.5), 0% | (0.30,0.00,0.00) / (0.300,-0.000,-0.000) | 39, -0.0, 12.09, 4.7
lift_0 | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 5% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, 12.12, 3.7

## time to 90 % of the step (s), overshoot
lift_up80: lift 0->80 mm: 9.17 s, overshoot 0.1 mm, mean speed 7.9 mm/s
lift_down0: lift 80->0 mm: 9.17 s, overshoot 0.1 mm, mean speed 7.9 mm/s
lift_40: lift 0->40 mm: 4.68 s, overshoot 0.1 mm, mean speed 7.7 mm/s
drive_up: wheels 90 % of final after 0.46 s, body after 0.48 s
lift_0: lift 40->0 mm: 4.67 s, overshoot 0.1 mm, mean speed 7.7 mm/s
