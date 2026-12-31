# combo

seg | lift cmd/got mm (FL FR RL RR) | width cmd/got mm (L R) | steer: cmd deg / end err / max err deg, peak rate rad/s, % time effort>=1.19 | wheel: req / motor / got rad/s (mean |.|), % effort>=1.49 | body cmd (vx,vy,wz) / true | base z mm, pitch deg, batt min V, max A
--|--|--|--|--|--|--
settle | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 -0.0 | 0 0 0 0 / 0.0 / 0.0, 0.00, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 0% | (0.00,0.00,0.00) / (0.000,0.000,0.000) | -1, -0.0, 12.23, 2.1
high_wide_drive | 80 / 80.0 80.0 80.0 80.0 | 108 / 108.0 108.0 | 0 0 0 0 / 0.0 / 16.8, 2.69, 0% | 7.50 / 7.50 / 7.50 (per wheel 7.5 7.5 7.5 7.5), 4% | (0.30,0.00,0.00) / (0.300,-0.000,-0.000) | 79, -0.0, 12.00, 7.9
narrow_drive | 0 / 0.0 0.0 0.0 0.0 | -120 / -120.0 -120.0 | 0 0 0 0 / 0.0 / 7.1, 1.13, 0% | 7.50 / 7.50 / 7.50 (per wheel 7.5 7.5 7.5 7.5), 0% | (0.30,0.00,0.00) / (0.300,0.000,-0.000) | -1, -0.0, 12.03, 6.6
width_while_drive | 0 / -0.0 -0.0 -0.0 -0.0 | 108 / 108.0 108.0 | 0 0 0 0 / 0.0 / 7.1, 1.13, 0% | 7.50 / 7.50 / 7.50 (per wheel 7.5 7.5 7.5 7.5), 1% | (0.30,0.00,0.00) / (0.300,0.000,-0.000) | -1, -0.0, 12.04, 5.6
end | 0 / -0.0 -0.0 -0.0 -0.0 | 0 / 0.0 0.0 | -90 90 -90 90 / 0.0 / 15.6, 2.50, 0% | 0.00 / 0.00 / 0.00 (per wheel 0.0 0.0 0.0 0.0), 37% | (0.00,0.00,0.00) / (0.000,-0.000,0.000) | -1, -0.0, 11.82, 11.2

## time to 90 % of the step (s), overshoot
high_wide_drive: lift 0->80 mm: 6.11 s, overshoot 0.0 mm, mean speed 11.8 mm/s
high_wide_drive: width 0->108 mm: 2.26 s, overshoot 0.0 mm, mean speed 43.0 mm/s
high_wide_drive: wheels 90 % of final after 1.15 s, body after 1.18 s
narrow_drive: lift 80->0 mm: 6.11 s, overshoot 0.0 mm, mean speed 11.8 mm/s
narrow_drive: width 108->-120 mm: 4.66 s, overshoot 0.0 mm, mean speed 44.0 mm/s
width_while_drive: width -120->108 mm: 4.66 s, overshoot 0.0 mm, mean speed 44.0 mm/s
end: width 108->0 mm: 2.26 s, overshoot 0.0 mm, mean speed 43.0 mm/s
