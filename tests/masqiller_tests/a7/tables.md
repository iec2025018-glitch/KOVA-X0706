| width offset | track | ride h | CoG x | CoG y | CoG z (above ground) | wheelbase | support polygon (x, ±y) |
|---|---|---|---|---|---|---|---|
| -0.120 | 0.236 | 0.00 | +0.9 mm | -1.4 mm | 174.9 mm | 0.281 | ±0.1403, ±0.118 |
| -0.120 | 0.236 | 0.04 | +0.9 mm | -1.4 mm | 191.7 mm | 0.281 | ±0.1403, ±0.118 |
| -0.120 | 0.236 | 0.08 | +0.9 mm | -1.4 mm | 208.5 mm | 0.281 | ±0.1403, ±0.118 |
| +0.000 | 0.476 | 0.00 | +0.9 mm | -1.4 mm | 174.9 mm | 0.281 | ±0.1403, ±0.238 |
| +0.000 | 0.476 | 0.04 | +0.9 mm | -1.4 mm | 191.7 mm | 0.281 | ±0.1403, ±0.238 |
| +0.000 | 0.476 | 0.08 | +0.9 mm | -1.4 mm | 208.5 mm | 0.281 | ±0.1403, ±0.238 |
| +0.108 | 0.692 | 0.00 | +0.9 mm | -1.4 mm | 174.9 mm | 0.281 | ±0.1403, ±0.346 |
| +0.108 | 0.692 | 0.04 | +0.9 mm | -1.4 mm | 191.7 mm | 0.281 | ±0.1403, ±0.346 |
| +0.108 | 0.692 | 0.08 | +0.9 mm | -1.4 mm | 208.5 mm | 0.281 | ±0.1403, ±0.346 |

| config | case | sim | textbook atan(d/h) | Δ | pass ±2° | sim-geometry model | Δ | pass ±2° | note |
|---|---|---|---|---|---|---|---|---|---|
| mid w+0.000 h0.04 | pitch_back | 34.5° | 36.4° | -1.9 | PASS | 34.9° | -0.4 | PASS | uphill_lifted_4mm, slid 4.6 mm, body -6.451° |
| mid w+0.000 h0.00 | pitch_fwd | 37.0° | 38.6° | -1.6 | PASS | 37.3° | -0.3 | PASS | uphill_lifted_4mm, slid 0.3 mm, body 6.464° |
| mid w+0.000 h0.04 | pitch_fwd | 34.2° | 36.0° | -1.8 | PASS | 34.5° | -0.3 | PASS | uphill_lifted_4mm, slid 4.6 mm, body 6.468° |
| mid w+0.000 h0.08 | pitch_fwd | 31.7° | 33.8° | -2.1 | FAIL | 32.1° | -0.4 | PASS | uphill_lifted_4mm, slid 9.1 mm, body 6.479° |
| mid w+0.000 h0.04 | pitch_fwd_steer0 | 31.9° | 36.0° | -4.1 | FAIL | 32.5° | -0.6 | PASS | no lift-off; slid/rolled away from 31.9 deg (limit = run-away onset), slid None mm, body None° |
| narrow w-0.120 h0.00 | roll_right | 31.2° | 33.7° | -2.5 | FAIL | 31.7° | -0.5 | PASS | uphill_lifted_4mm, slid 0.1 mm, body 7.671° |
| narrow w-0.120 h0.04 | roll_right | 28.5° | 31.3° | -2.8 | FAIL | 29.0° | -0.5 | PASS | uphill_lifted_4mm, slid 5.4 mm, body 7.708° |
| narrow w-0.120 h0.08 | roll_right | 26.1° | 29.2° | -3.1 | FAIL | 26.6° | -0.5 | PASS | uphill_lifted_4mm, slid 10.8 mm, body 7.731° |
| mid w+0.000 h0.00 | roll_right | 53.9° | 53.5° | +0.3 | PASS | 53.6° | +0.2 | PASS | uphill_lifted_4mm, slid 4.0 mm, body 3.034° |
| mid w+0.000 h0.04 | roll_right | 51.3° | 51.0° | +0.3 | PASS | 51.1° | +0.2 | PASS | uphill_lifted_4mm, slid 2.5 mm, body 3.217° |
| mid w+0.000 h0.08 | roll_right | 48.9° | 48.6° | +0.3 | PASS | 48.7° | +0.2 | PASS | uphill_lifted_4mm, slid 4.9 mm, body 3.394° |
| wide w+0.108 h0.00 | roll_right | 63.2° | 63.1° | +0.1 | PASS | 63.0° | +0.2 | PASS | uphill_lifted_4mm, slid 3.1 mm, body 1.652° |
| wide w+0.108 h0.04 | roll_right | 61.1° | 60.9° | +0.2 | PASS | 60.9° | +0.2 | PASS | uphill_lifted_4mm, slid 1.5 mm, body 1.763° |
| wide w+0.108 h0.08 | roll_right | 59.0° | 58.8° | +0.2 | PASS | 58.8° | +0.2 | PASS | uphill_lifted_4mm, slid 2.9 mm, body 1.861° |
| narrow w-0.120 h0.04 RIGID | pitch_fwd | 38.8° | 36.0° | +2.8 | FAIL | 38.8° | -0.0 | PASS | no lift-off; slid/rolled away from 38.8 deg (limit = run-away onset), slid None mm, body None° |
| narrow w-0.120 h0.00 RIGID | roll_right | 36.8° | 33.7° | +3.1 | FAIL | 36.9° | -0.1 | PASS | no lift-off; slid/rolled away from 36.8 deg (limit = run-away onset), slid None mm, body None° |
| narrow w-0.120 h0.04 RIGID | roll_right | 34.6° | 31.3° | +3.3 | FAIL | 34.4° | +0.2 | PASS | uphill_lifted_4mm, slid 0.2 mm, body 0.153° |
| narrow w-0.120 h0.08 RIGID | roll_right | 32.4° | 29.2° | +3.2 | FAIL | 32.2° | +0.2 | PASS | uphill_lifted_4mm, slid 0.2 mm, body 0.131° |

brake-limited hold (steer 0, pitch fwd) h=0.0: 34.54 deg
brake-limited hold (steer 0, pitch fwd) h=0.04: 33.38 deg
brake-limited hold (steer 0, pitch fwd) h=0.08: 32.29 deg
