# 18: GitHub sync copies this folder (docs/change_reasons) and the recordings folder

| | |
|---|---|
| Component | `~/swerve_metrics/sync_github.sh` |
| When | 25 Dec, before 04:22:41 (live mtime). The exact time of each line is not recorded. |
| Status | **Live** |
| Backups | `~/swerve_metrics/local_backups/sync_github.sh.pre_changereasons` (kept local: it contains the secret-scan patterns) (before the change_reasons line), `~/swerve_metrics/local_backups/sync_github.sh.pre_recordings` (before the recordings line) |

## Symptom
The user asked for a "reasons of change" folder in the repo docs. Nothing copied `~/swerve_metrics/change_reasons/` to
the repo.

## What was changed
- `mkdir -p $R/docs/change_reasons && rsync -a --delete "${EX[@]}" ~/swerve_metrics/change_reasons/ $R/docs/change_reasons/`
- A second line (reason not recorded beyond the line itself): `rsync -a --delete --max-size=45M --exclude="*.npz"
  --exclude="*.png.tmp" ~/swerve_metrics/recordings/ $R/recordings/`

## Why this way
- `rsync --delete` mirrors the folder, so a file removed here also disappears from the repo, and the repo matches the
  local index.
- The recordings line's 45 MB cap and `*.npz` exclusion are probably related to the 23:36 repair, but this is not
  recorded. In that repair pushes had hung on 55–60 MB `.pkl` recordings (2.7 GB), and the sync was changed to skip
  files > 40 MB (PROGRESS_LOG 23:36).

## Evidence
Not recorded: the next successful push showing `docs/change_reasons/` was still pending when this was written.

## Side effects and risks
- Whatever is written here is **published to GitHub.** The folder must not hold secrets, tokens or personal emails. None
  are written here.
- `--delete` on recordings: a recording deleted locally is also deleted from the repo working copy on the next sync.

## How to roll back
Copy `~/swerve_metrics/local_backups/sync_github.sh.pre_changereasons` (kept local: it contains the secret-scan patterns) back (removes both lines), or `.pre_recordings` (removes only the
recordings line).
