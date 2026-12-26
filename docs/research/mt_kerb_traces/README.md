# Sideways position of the five recorded `mt` kerb runs (answers to partner PR #17)

1. Yes: our `mt/best_policy.npz` is md5 61526fced82c481cd952fd8baf45be1d.
2. Traces are here (`x` = distance along the lane, `y` = sideways; kerbs are 1.6 m wide, so |y| up to 0.8 is on the kerb line).
3. Agreed: the pass rule must need the wheels on the kerb. Not changed yet, because the fork plate has to be settled first.

| Run | 40 mm: time fully on the kerb line / fully beside | 60 mm: same | 80 mm |
|---|---|---|---|
| steps_cpu_final_rec | 68 % / 7 % (y up to 1.20) | 35 % / 49 % (up to 2.85) | beside the whole way (y 1.74-2.42) |
| steps_cpu_final_rec2 | 50 % / 17 % | 83 % / 0 % | not reached |
| steps_cpu_fix_rec | 18 % / 71 % | partly on only (y -0.67..-0.53) | not reached |
| steps_cpu_fix_rec2 | 73 % / 0 % | 36 % / 38 % | not reached |
| steps_handover_mt | 18 % / 50 % | 100 % / 0 % (not passed) | not reached |

This shows position only. Being on the kerb line does not prove the wheels were on top.
