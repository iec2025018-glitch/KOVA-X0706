# JOSS submission checklist: RQ5 software paper (status 11 Dec 2026)

Status key: **DONE**, **PARTIAL**, **MISSING**. Repository = https://github.com/iec2025018-glitch/KOVA-X0706
(local copy `~/KOVA-X0706`, 11 commits, first commit 10 Dec 2026). JOSS requirements below are from general
knowledge of the JOSS author and reviewer guides, not fetched. Re-read the current guides before submitting,
because JOSS updates them.

## Blocking items (JOSS will not review without these)

| # | Item | Status | What is missing / action |
|---|---|---|---|
| 1 | Public repository | **MISSING** | The repository is private. Make it public, or publish a cleaned public repository. |
| 2 | Secrets removed before going public | **MISSING** | PROGRESS_LOG.md says a GitHub token was pasted in chat and must be revoked. `sync_github.sh` refuses files that look like secrets, but scan the **whole git history** (e.g. with gitleaks or trufflehog) before making the repository public. Revoke the token in any case. |
| 3 | OSI-approved licence file | **PARTIAL** | Every `package.xml` declares Apache-2.0, and `terrain_costmap/LICENSE` exists. There is **no top-level LICENSE**, and the other packages have no LICENSE file. Add a top-level Apache-2.0 `LICENSE` (with the copyright holder chosen by the authors) and, if wanted, per-package copies. |
| 4 | Third-party licence compatibility | **PARTIAL** (checked below, needs the authors' sign-off) | See "Third-party licences". |
| 5 | Sustained open development | **MISSING** | The repository is one day old and private. JOSS looks for a public development history showing sustained effort; LIT_CHECK.md notes about 3 months. Check the current JOSS rule. Earliest realistic submission is about 3 months after the repository goes public. |
| 6 | Authors, ORCIDs, affiliations | **MISSING** | `paper.md` has placeholders `AUTHOR NAME` / `AFFILIATION` / a dummy ORCID. Fill these in with the people who made substantial contributions. |
| 7 | Disclosure of AI-assisted development | **MISSING** (check policy) | PROGRESS_LOG.md shows much of the code, tests and this paper draft were produced with AI coding agents. Check JOSS's current policy on generative-AI use and on human authorship and scholarly effort, and add whatever disclosure it requires (for example in the paper and the README). |
| 8 | Archive DOI (Zenodo or similar) | **MISSING** | Needed at acceptance. Tag a release (e.g. `v1.0.0`), archive it on Zenodo, and put the DOI into the JOSS review thread. No release or tag exists yet. |

## Paper

| # | Item | Status | Notes |
|---|---|---|---|
| 9 | `paper.md` with JOSS YAML header | **DONE** (draft 1) | Title, tags, authors (placeholder), affiliations (placeholder), date, bibliography. |
| 10 | Length 750–1750 words | **DONE** | 1665 words from Summary to Limitations and 1716 words including acknowledgements (comments, YAML and the reference list excluded). There is little room left; if a section is added (item 12), trim elsewhere. |
| 11 | Sections: Summary, Statement of need, Software, Quality control, Acknowledgements, References | **DONE** | Acknowledgements text is a placeholder plus asset credits. |
| 12 | Other sections the current guide may require | **CHECK** | Recent JOSS guidance may ask for extra sections, e.g. state of the field, software design, research impact, or an AI-use statement. The draft has a short state-of-the-field paragraph inside "Statement of need". Add any newly required section. |
| 13 | References verified | **PARTIAL** | 7 entries come from LIT_CHECK.md (verified). 8 entries (ROS 2, Gazebo, DART, Nav2, slam_toolbox, robot_localization, RoboTerrain, USGS 3DEP) are marked `% VERIFY` in `paper.bib`: check DOIs, pages and years, and add a commit hash for RoboTerrain. Consider also citing `ros2_control` and MPPI (not added because their citation data were not checked). |
| 14 | Paper builds | **NOT TESTED** | Nothing was built here (writing only). Run the JOSS paper action (openjournals `inara` / GitHub Action `openjournals/openjournals-draft-action`) on the public repository. |
| 15 | No unsupported claims | **DONE** (draft) | Every number has an HTML source comment. One inconsistency to resolve: gate A3 is marked "Pass" in ROADMAP.md although rest jitter 0–0.4 mm exceeds the stated < 0.1 mm criterion and spin changed 5.6 % (> 5 %). Fix the criterion or the verdict. |
| 16 | Software name | **MISSING** | `masqiller-sim` is a placeholder; use the public repository name. |

## Software quality

| # | Item | Status | Notes |
|---|---|---|---|
| 17 | Installation instructions | **PARTIAL** | Top-level README has `fetch_assets.sh` + `colcon build`. Missing: a list of apt dependencies for ROS 2 Lyrical / Gazebo Sim 10, GPU requirements, disk size of the Yosemite rebuild (1.6 GB of generated assets), and the expected download time from USGS/USDA. |
| 18 | Example usage | **PARTIAL** | Per-package READMEs have commands. Add a short "first run" walkthrough: spawn masqiller on rt_rubicon, drive, change width and height, turn on the guard and leveller. |
| 19 | Reproducing the paper's numbers | **MISSING** | Scripts and logs are in `tests/masqiller_tests`. Add one document that maps each paper number to the script that produces it, with the expected runtime. |
| 20 | Documentation consistency | **PARTIAL** | `masqiller_description/README.md` still says "ROS 2 Jazzy, Gazebo Harmonic" and describes the Unitree L2 3D lidar. The stack runs on ROS 2 Lyrical / Gazebo Sim 10, and the sensor suite changed on 11 Dec to RPLIDAR A1M8 + 3 x BMI088. `swerve_sim_env/README.md` reports speed and drive numbers for the older `swerve_test_rig` (150 mm wheels), not masqiller: label them clearly or move them. `VALIDATION_COURSES.md` says the validation world needs an install rule, but ROADMAP says it is installed: reconcile. |
| 21 | API / parameter documentation | **PARTIAL** | Node docstrings and the hardware README are detailed. There is no generated API documentation; for ROS nodes a parameter/topic table per node in the READMEs is enough. |
| 22 | Automated tests | **PARTIAL** | gtest: `masqiller_hardware/test/test_protocol.cpp`, `masqiller_terrain_layer/test/test_traversability_cost.cpp`, `terrain_costmap/test/test_plane_fit.cpp`. Self-tests: `imu_fusion.py --selftest`, `masqiller_bringup/tools/mock_selftest.py` (13/13, needs a running mock launch). The simulation tests in `tests/masqiller_tests` are long-running and manual. Missing: unit tests for `swerve_driver.py` (module-flip choice, width feed-forward), `swerve_odometry.py`, `stability_guard.py` (margin vs the A7 table), `motor_model.py` (hold-angle formula) and `lift_actuator.py`. These can all run without Gazebo. |
| 23 | Continuous integration | **MISSING** | No `.github/workflows`. Add a workflow that runs `colcon build` + `colcon test` + the Python self-tests on ROS 2 Lyrical (headless, no Gazebo needed for the unit tests). |
| 24 | Community guidelines | **MISSING** | No CONTRIBUTING.md, CODE_OF_CONDUCT.md or issue templates. JOSS requires clear guidelines for (1) contributing, (2) reporting issues and (3) seeking support. |
| 25 | Package metadata | **PARTIAL** | Most `package.xml` files list the maintainer as `user <user@example.com>`. Replace with real maintainer details (the authors' choice). |
| 26 | Citation file | **MISSING** (optional) | Add `CITATION.cff`, updated with the JOSS DOI after acceptance. |
| 27 | Scope: which packages are part of the submission | **CHECK** | The repository also contains `swerve_test_rig` (the older rig) and two terrain-costmap packages (`terrain_costmap`, `masqiller_terrain_layer`; the latter is new and not yet validated). Decide what is in scope and say so in the README. The paper does not claim the traversability layer as a contribution. |

## Third-party licences (`swerve_sim_env/third_party/roboterrain/` and README data credits)

| Component | Licence | Compatible with an Apache-2.0 project? | Action |
|---|---|---|---|
| RoboTerrain world files, actor trajectories, actor publisher and metrics code (Jack Vice) | Apache-2.0 | Yes | Keep the licence text (present). Check whether upstream ships a NOTICE file; if so, it must be redistributed. Modified files should carry a "changed" note (README_roboterrain.md documents the changes). |
| Inspection site mesh and textures (Clearpath `cpr_inspection_gazebo`, via RoboTerrain) | BSD-3-Clause | Yes | Keep the copyright notice (present: `LICENSE-clearpath-BSD-3-Clause.txt`, `LICENSE-cpr_gazebo-upstream.txt`). The upstream file still has template text ("<organization>", "<COPYRIGHT HOLDER>"); it is reproduced as received, which is fine. |
| Rubicon, Null Island, Coast Water (Open Robotics) and walking actor (Mingfei), Gazebo Fuel | CC-BY-4.0 | Yes for assets (CC-BY is not a software licence, but JOSS's OSI requirement applies to the software; assets may carry their own licence) | Attribution and list of modifications are in `NOTICE-Fuel-CC-BY-4.0.txt`. The Rubicon mesh is not in git (`fetch_assets.sh`). Keep the notice in the public repository and in the README. |
| Yosemite ground textures (Poly Haven, used in the near-ground meshes) | CC0 | Yes | Generated assets are not in git. Mention in the README credits (currently only in the Suite A text). |
| USGS 3DEP elevation, USDA NAIP imagery | Public domain | Yes | Credit in README (present). |
| ERA5 / ERA5-Land via Open-Meteo | CC-BY-4.0 | Yes | Credit in README (present). Check Open-Meteo's terms for redistribution of derived values in `yosemite.sdf`. |
| masqiller CAD meshes (Fusion 360 export, `masqiller_description/meshes`) | Not stated | Depends on owner | Confirm the authors own the design and may publish the meshes under the project licence. |
| Firmware outlines (`masqiller_hardware/firmware/*.ino`) | Apache-2.0 (package) | Yes | Check any Arduino/library code copied in; the outlines are untested (PROGRESS_LOG.md). |

## Honest-status items reviewers will look for (already stated in the paper)

- A4 real-time factor fails (0.43–0.63 while driving on flat ground, 0.35–0.37 on Rubicon; measured on a busy machine).
- A5, A6 and A8 are modelled from datasheet or literature values, with no calibration yet.
- Nav2 reached 6 of 10 goals, and only four ended within 10 cm. Measured before the planning work, with the old 3D lidar and sensor noise off.
- No real-robot data. The A10 course runner and metrics script are not written.
- The Yosemite worlds still use the ODE collision detector, and their wheel penetration is not yet checked.

## Suggested order

1. Revoke the token, scan the history, then add the LICENSE, CONTRIBUTING and CODE_OF_CONDUCT files, and fix the README inconsistencies.
2. Make the repository public and add CI with the Gazebo-free unit tests.
3. Develop in public for the period JOSS expects (about 3 months per LIT_CHECK.md). In that time, write the A10 runner, run the first real-robot courses if possible, and update the paper's numbers.
4. Fill in the authors, verify the `% VERIFY` references, build the paper with the JOSS action, and submit. After acceptance, archive on Zenodo.
