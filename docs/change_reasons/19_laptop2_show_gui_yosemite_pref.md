# 19: Laptop-2 GUI follower prefers Yosemite sims (show_gui.sh, on the second laptop)

| | |
|---|---|
| Component | `show_gui.sh` in the WSL environment on laptop 2 (the GUI follower that attaches a Gazebo window to the running test sim) |
| When | 25 Dec, ~01:41 (PROGRESS_LOG 01:41: "GUI follower now prefers Yosemite sims (show_gui.sh.pre_yospref)") |
| Status | **Inactive.** The laptop-2 showcase was stopped at the user's request at 02:16 (PROGRESS_LOG 02:16), and laptop 2 has run headless since. |
| Backup | `show_gui.sh.pre_yospref` on **laptop 2**. Not inspected for this document: this documentation pass is read-only and does not log in to laptop 2. The main-laptop copy `~/remote_sim/wsl/show_gui.sh` is the version **without** the preference. |

## Symptom
Not recorded beyond the log line. In the main-laptop copy, the follower attaches the GUI to the newest sim (preferring
slot 0 at start), with no preference for Yosemite. The likely motive is the user's request to see the Yosemite tests
(PROGRESS_LOG 22:43), but this is an inference.

## What was changed
Not recorded in detail, and the diff is not available on this machine.

## Evidence / risks
Not recorded. It is display only: no test behaviour depends on it. The follower's memory guard (close the GUI when WSL
is short of memory, "tests always win") is in the main-laptop copy, and the PROGRESS_LOG does not say it was changed.

## How to roll back
On laptop 2: copy `show_gui.sh.pre_yospref` back. Not needed while the showcase is off.
