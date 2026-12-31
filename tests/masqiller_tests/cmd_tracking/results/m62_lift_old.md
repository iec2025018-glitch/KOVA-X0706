# m62_lift_old

seg | lift cmd/got mm (FL FR RL RR) | width cmd/got mm (L R) | steer: cmd deg / end err / max err deg, peak rate rad/s, % time effort>=1.19 | wheel: req / motor / got rad/s (mean |.|), % effort>=1.49 | body cmd (vx,vy,wz) / true | base z mm, pitch deg, batt min V, max A
--|--|--|--|--|--|--
settle | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / nan / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, -
lift_up80 | 80 / 80.0 80.0 80.0 80.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / nan / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | 79, -0.0, -
lift_down0 | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / nan / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, -
lift_40 | 40 / 40.0 40.0 40.0 40.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / nan / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | 39, -0.0, -
drive_up | 40 / 40.0 40.0 40.0 40.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 7.50 / nan / 7.50 (per wheel 7.5 7.5 7.5 7.5), 0% | (0.30,0.00,0.00) / (0.300,-0.000,-0.000) | 39, -0.0, -
lift_0 | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / nan / 0.00 (per wheel 0.0 0.0 0.0 0.0), 5% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, -

## time to 90 % of the step (s), overshoot
lift_up80: lift 0->80 mm: 6.11 s, overshoot 0.0 mm, mean speed 11.8 mm/s
lift_down0: lift 80->0 mm: 6.11 s, overshoot 0.0 mm, mean speed 11.8 mm/s
lift_40: lift 0->40 mm: 3.11 s, overshoot 0.0 mm, mean speed 11.6 mm/s
drive_up: wheels 90 % of final after 0.46 s, body after 0.47 s
lift_0: lift 40->0 mm: 3.11 s, overshoot 0.0 mm, mean speed 11.6 mm/s
