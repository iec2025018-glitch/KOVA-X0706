### A drawbar pull vs slip (drive 0.3 m/s, backward force on base_link)

| DP/W | default | asphalt | grass | grass,noslip | sand |
|---|---|---|---|---|---|
| 0.0 | s 0.000 (v 0.300) | s -0.000 (v 0.300) | s -0.000 (v 0.300) | s -0.000 (v 0.300) | s -0.000 (v 0.300) |
| 0.1 | s 0.000 (v 0.300) | s 0.012 (v 0.296) | s 0.060 (v 0.282) | s 0.000 (v 0.300) | s 0.140 (v 0.258) |
| 0.2 | s 0.000 (v 0.300) | s 0.024 (v 0.293) | s 0.120 (v 0.264) | s 0.000 (v 0.300) | s 0.280 (v 0.216) |
| 0.3 | s 0.000 (v 0.300) | s 0.036 (v 0.289) | s 0.180 (v 0.246) | s 0.000 (v 0.300) | s 0.420 (v 0.174) |
| 0.4 | s 0.034 (v 0.290) | s 0.048 (v 0.286) | s 0.353 (v 0.194) | s 0.032 (v 0.290) | pushed back v -0.09 |
| 0.5 | s 0.000 (v 0.300) | s 0.060 (v 0.282) | pushed back v -0.14 | pushed back v -0.12 |  |
| 0.6 | s 0.000 (v 0.300) | s 0.072 (v 0.278) |  |  |  |
| 0.7 | s 0.000 (v 0.300) | s 0.086 (v 0.274) |  |  |  |
| 0.8 | s 0.000 (v 0.300) | s 0.187 (v 0.244) |  |  |  |
| 0.9 | s 0.000 (v 0.300) | pushed back v -0.12 |  |  |  |
| 1.0 | s 0.496 (v 0.061) |  |  |  |  |
| 1.1 | pushed back v -2.79 |  |  |  |  |

### B climb (emulated slope, drive 0.3 m/s up) and C hold (wheels braked)

| surface | expected tan th = mu | climbs up to | first fail | hold up to | first slide (v m/s) |
|---|---|---|---|---|---|
| default | 1.0 (atan 45.0 deg) | 45 deg (slip 0.647) | - | 40 deg | 45 deg (0.1897) |
| asphalt | 0.8 (atan 38.7 deg) | 35 deg (slip 0.07) | 40 deg (v -0.2229) | 35 deg | 40 deg (0.1531) |
| grass | 0.4 (atan 21.8 deg) | 20 deg (slip 0.205) | 25 deg (v -0.087) | 20 deg | 25 deg (0.2216) |
| grass,noslip | 0.4 (atan 21.8 deg) | 20 deg (slip 0.0) | 25 deg (v -0.0838) | 20 deg | 25 deg (0.2116) |
| sand | 0.35 (atan 19.3 deg) | 15 deg (slip 0.362) | 20 deg (v -0.109) | 15 deg | 20 deg (0.087) |

### B climb detail: slip vs slope

- default: 5 deg: s 0.0 v 0.3, 10 deg: s 0.0 v 0.3, 15 deg: s 0.0 v 0.3, 20 deg: s 0.0 v 0.3, 25 deg: s 0.0 v 0.3, 30 deg: s 0.0 v 0.3, 35 deg: s 0.0 v 0.3, 40 deg: s 0.0 v 0.3, 45 deg: s 0.647 v 0.1058
- asphalt: 5 deg: s 0.01 v 0.2969, 10 deg: s 0.021 v 0.2938, 15 deg: s 0.031 v 0.2907, 20 deg: s 0.041 v 0.2877, 25 deg: s 0.051 v 0.2848, 30 deg: s 0.06 v 0.282, 35 deg: s 0.07 v 0.279, 40 deg: s 1.743 v -0.2229
- grass: 5 deg: s 0.052 v 0.2843, 10 deg: s 0.104 v 0.2688, 15 deg: s 0.155 v 0.2535, 20 deg: s 0.205 v 0.2385, 25 deg: s nan v -0.087
- grass,noslip: 5 deg: s 0.0 v 0.3, 10 deg: s 0.0 v 0.3, 15 deg: s 0.0 v 0.3, 20 deg: s 0.0 v 0.3, 25 deg: s nan v -0.0838
- sand: 5 deg: s 0.122 v 0.2634, 10 deg: s 0.243 v 0.2271, 15 deg: s 0.362 v 0.1913, 20 deg: s 1.363 v -0.109

### D lateral (0.3 m/s crab, side force on base_link)

| steer deg | Fy/W | default | asphalt | grass | grass,noslip | sand |
|---|---|---|---|---|---|---|
| 0 | 0.0 | drift +0.0 deg, v_side +0.000, s_long -0.0 | drift +0.0 deg, v_side +0.000, s_long -0.0 | drift +0.0 deg, v_side +0.000, s_long -0.0 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift +0.0 deg, v_side +0.000, s_long -0.0 |
| 0 | 0.1 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -0.9 deg, v_side -0.004, s_long -0.0 | drift -4.3 deg, v_side -0.022, s_long -0.0 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift -8.0 deg, v_side -0.042, s_long 0.0 |
| 0 | 0.2 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -1.7 deg, v_side -0.009, s_long 0.0 | drift -8.5 deg, v_side -0.045, s_long 0.0 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -15.6 deg, v_side -0.084, s_long 0.0 |
| 0 | 0.3 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -2.6 deg, v_side -0.013, s_long 0.0 | drift -12.7 deg, v_side -0.068, s_long 0.0 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -22.8 deg, v_side -0.126, s_long 0.001 |
| 0 | 0.4 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -3.4 deg, v_side -0.018, s_long 0.0 | drift -18.0 deg, v_side -0.097, s_long 0.002 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift -71.5 deg, v_side -0.891, s_long 0.005 |
| 30 | 0.2 | drift -0.0 deg, v_side -0.000, s_long -0.0 | drift -1.6 deg, v_side -0.008, s_long 0.024 | drift -8.9 deg, v_side -0.041, s_long 0.121 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift -19.6 deg, v_side -0.077, s_long 0.279 |
| 60 | 0.2 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift -0.4 deg, v_side -0.002, s_long 0.021 | drift -2.5 deg, v_side -0.011, s_long 0.104 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift -6.2 deg, v_side -0.023, s_long 0.293 |
| 90 | 0.2 | drift -0.0 deg, v_side -0.000, s_long 0.0 | drift -0.0 deg, v_side -0.000, s_long 0.024 | drift -0.1 deg, v_side -0.000, s_long 0.12 | drift +0.0 deg, v_side +0.000, s_long 0.0 | drift -0.5 deg, v_side -0.002, s_long 0.28 |
