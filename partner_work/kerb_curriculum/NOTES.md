# How far did the kerb curriculum go?

**Result:** both CPU policies trained on obstacles up to **60 mm**, the full range of the env. The "at most 30 mm" in
`docs/FINAL_REPORT_20261225.md` is wrong for them.

Height = 20 + 40 x level (mm), from `_setup_steps`. Each episode draws its difficulty between 0 and the current level.

| Policy | Best policy saved at | Steps level then | Max height trained | Level 1.0 reached at |
|---|---|---|---|---|
| `mt` | update 1020 | 1.0 | 60 mm | update 520 |
| `mt_fixtip` | update 1200 | 1.0 | 60 mm | update 520 |
| `gpu` (both files) | not in these logs | not trained on kerbs, per the final report | none | never |

- The save points are recomputed from `mt_eval.csv` with the trainer's own score. They are not stored in the policy file.
- "Steps" mixes full-width kerbs, loose rocks and Yosemite ground, so a steps success rate is not a kerb success rate.
  `partner_work/kerb80/` tests kerbs alone.

**Also found:** `mt_fixtip` is not an independent training run. The first 109 rows of its log are identical to all of
`mt`'s, so it resumed from `mt` and trained further on the fixed env. The paper cannot count the two as separate seeds.

Sources: `results/rl_fastsim/mt_train.csv`, `mt_eval.csv`, `fastsim/rl_fixtip/mt_train.csv`, `mt_eval.csv`.
