# 14: make_yosemite_reconf.py writes the world atomically and skips unchanged rewrites

| | |
|---|---|
| Component | `~/swerve_metrics/masqiller_tests/planning/demo/make_yosemite_reconf.py` |
| When | Staged 25 Dec 04:06 |
| Status | **Staged, not live** (`codefix_staged/`). Planned: installed at 07:17 if gates pass. |
| Backup (after install) | `codefix_staged/backup/swerve_metrics/masqiller_tests/planning/demo/make_yosemite_reconf.py.pre_codefix` |

## Symptom
No failure is recorded that this exact cause produced. This is a preventive fix. The related, recorded incidents: all
sims shared the generated files under `~/.ros/masqiller_sim` (a race, fixed per GZ_PARTITION at 22:01, PROGRESS_LOG),
and several sims start in parallel through `start_demo.sh` (h1–h3, RL trial queue).

## Root cause
`start_demo.sh` runs `make_yosemite_reconf.py` at every Yosemite start, and it rewrote `yosemite_reconf.sdf` in place
with `open(...,'w').write(...)`. A second sim starting at the same moment can open a half-written world.

## What was changed
Staged diff, +48/−3:
- `atomic_write()`: write to a temp file in the same directory, `fsync`, copy the old mode, then `os.replace()`. Readers
  see either the old file or the new one, never half of it.
- Skip when nothing changed. The SHA-256 of the inputs (this script, `yosemite_demo.sdf`, `dem_core.npy`, the steps
  flag) and of the output are kept in `.<world>.sha256`. If both match, the world is not rewritten (message to stderr).
  `YR_FORCE=1` always regenerates.
- stdout (the `spawn z …` line that start_demo.sh parses) is unchanged.

## Why this way
- **Rename is atomic on the same filesystem.** That is the standard way to replace a file that other processes may be
  reading. The temp file is created in the target directory for that reason.
- **Skipping the rewrite also keeps the world's mtime stable,** which matters for anything that caches it.
  *(Reasoning for this document.)*
- **Hashing the output as well as the inputs** means a hand-edited or damaged world is regenerated.

## Evidence
`install.sh` test (not yet run): run a copy twice; the first output must be byte-identical to the deployed
`yosemite_reconf.sdf`, and the second run must report "not rewritten".

## Side effects and risks
A hidden `.yosemite_reconf.sdf.sha256` file appears next to the world. If `dem_core.npy` is replaced by a file with
identical bytes, nothing happens, which is correct.

## How to roll back
`codefix_staged/install.sh --rollback`.
