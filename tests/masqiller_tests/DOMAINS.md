# ROS_DOMAIN_ID map (Masqiller sims) — 11 Dec 15:56

## Why (DDS ports vs the Linux ephemeral range)
- RTPS ports for a domain d (Fast DDS defaults):
  - base `PB = 7400 + 250·d`;
  - discovery multicast `PB+0`, user multicast `PB+1`;
  - per participant p: unicast discovery `PB+10+2p` and unicast user `PB+11+2p`.
- This host: `net.ipv4.ip_local_port_range = 32768 60999`; no reserved ports.
- So the domains we use start at these ports:

  | domain | ports start at | where that falls |
  |---|---|---|
  | 101 | 32650 | only participants p ≥ 54 reach the ephemeral range |
  | 102 | 32900 | all inside |
  | 108 | 34400 | all inside |
  | 111 | 35150 | all inside |
  | 120 | 37400 | all inside |
  | 141 | 42650 | all inside |
  | 163 | 48150 | all inside |

- Any other process's outgoing UDP socket (auto-bound to a random ephemeral port) can hold one of those ports when a participant starts. The participant then cannot bind it:
  - a unicast clash makes Fast DDS move to the next participant ID;
  - a clash on the multicast/well-known ports breaks discovery.
- ROS 2 docs, "The ROS_DOMAIN_ID" concept page (https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Domain-ID.html):
  - Linux uses 32768–60999 as ephemeral ports;
  - to be safe on Linux, choose a domain ID between 0 and 101 inclusive;
  - near 101 the number of participants per domain drops (domain 101 allows 54).
  - (The live page was behind bot protection when this was written, 11 Dec; the content above is from the published page.)

## Evidence gathered (11 Dec ~15:45)
- **Snapshot of open ports (`ss -tuanp`):** 342 sockets, 220 of them in 32768–60999.
  - 58 UDP sockets sit in the ephemeral range. They are spread over the DDS port blocks of domains 103–210, held by participants of the *safe-domain* sims (64, 65, 96, 97). Examples:
    - UDP 33225 (python3, dom 65) = domain 103, p=32 user port;
    - UDP 33543 (parameter_bridge, dom 97) = domain 104, p=66;
    - UDP 35089 (dom 65) = domain 110, p=89;
    - UDP 42747 (robot_state_publisher, dom 96) = domain 141, p=43.
  - The rest are TCP (gz-transport/ZeroMQ, browser). TCP does not block a UDP bind.
  - None of these sockets sat on a `PB+0/PB+1` port of a domain in use at that moment.
  - **Result:** the mechanism is live on this host. It was not caught in the act.
- **Failures checked against domains:**
  - **mix3 (domain 111):** after run 1 nothing came up. But mix1, mix2 and probe1–4 ran fine on 111 the same day.
  - **LB trac_side15|lb (domain 108):** same signature as mix3.
  - **Rubicon motor gate "Nav2 never came up" (09:25):** ran in **domain 88** (planning/harness.sh), which is outside the ephemeral range. So at least one hang of this kind is *not* caused by the domain.
- **Logs:** no Fast DDS bind or "Address already in use" errors in masqiller_tests/logs (Fast DDS does not log them at the default verbosity).
- **Estimate:** about 58 UDP ephemeral sockets in 28 232 ports gives roughly 0.2 % per port per start, about 0.4 % per sim start for the two multicast ports, plus unicast shifts.
- **Verdict: LIKELY CONTRIBUTOR, NOT CONFIRMED** as the cause of mix3 or LB.
  - The remap removes the risk at no cost.
  - Keep investigating the other hang modes: the readiness loop accepting stale state, and Nav2 load_node timeouts under CPU load.

## Mapping (one line per campaign; every former ≥101 ID now has its own ID in 1–100)
| domain | was | partition | script(s) | status |
|---|---|---|---|---|
| 0 / 1 | – | (none) / yosemite | launchers/*.sh (GUI demos) | unchanged |
| 21 | 101 | stab_<TAG> | masqiller_tests/stab101/harness.sh (also used by research/fault_tolerant_3wheel/sim/run_fault.sh, stab101/fault_resume.sh, run_dyn.sh) | **PENDING** (executing) |
| 22 | 102 | fastsim_rough | fastsim/gz/run_rough.sh | done |
| 23 | 103 | fastsim_set | fastsim/gz/run_rough_set.sh (done), fastsim/gz/run_rough_set2.sh | set2 **PENDING** (executing) |
| 24 | 103 | soil_<TAG> | research/terramechanics/soil_harness.sh | done |
| 25 | 104 | safety_<tag> | masqiller_tests/safety/safety_sim.sh, safety/kill_mine.sh | done |
| 26 | 105 | calib_<tag> | ~/ros2_ws/src/masqiller_calibration/test/sim/common.sh (+ run_robot.sh comment) | done |
| 27 | 106 | enc_<tag> | research/steer_encoders/sim/harness.sh (lock now .domain27.lock), enc_test.py, run_all.sh/run2.sh comments | done |
| 28 | 107 | timing_<tag> | research/timing_model/harness.sh, timing_eval.py | done |
| 29 | 108 | lean_<TAG> | research/load_balancing/sim/lb_harness.sh default `${LB_DOMAIN:-108}` | **PENDING** (executing) |
| 31 | 109 | loc_<tag> | masqiller_tests/loc/harness.sh, loc_run.py, elev_att.py, att_log.py, eval_stack.launch.py, bundle/sim/fused_prod_check.py | done |
| 32 | 110 | sysid_<tag> | sysid/sim/harness.sh (+ run_all_gz.sh comment) | done |
| 33 | 110 | a110 | masqiller_tests/a5/run_seq.sh, a5/drive_test.py (guard: must be 33) | done |
| 34 | 111 | reconf_<TAG> | research/reconfig_bt/harness.sh, killpart.sh (`${RECONF_DOMAIN:-34}`), rig.py/smoke.py docs (done); harness2.sh default `${RECONF_DOMAIN:-111}` | harness2 **PENDING** (executing) |
| 35 | 112 | fw_sil | ~/ros2_ws/src/masqiller_hardware/firmware/masqiller_teensy/test/host/sil/sil_run.sh (`${ROS_DOMAIN_ID:-35}`) | done |
| 36 | 120 | a120 | masqiller_tests/a6/run_combine.sh | done |
| 37 | 121 | a121 | masqiller_tests/a6/run_presets.sh | done |
| 38 | 141 | a141 | masqiller_tests/a7/run.sh | done |
| 42 | – | user_yosemite | user_sim/yosemite_gui.sh (user GUI) | reserved |
| 50–56 (default 53) | 160–169 (163) | a<DOM> | masqiller_tests/nav/run.sh, nav/common.py | done |
| 57 | – | rt_port_$$ | roboterrain_tests/test_launch.sh | unchanged |
| 58 / 66 | – | yos_test_$$ | ros2_ws/src/swerve_sim_env/scripts/yosemite_real/test_yosemite.sh, capture_effects.py | unchanged |
| 64 | (111) | reconf_mix4 | research/reconfig_bt/rerun5.sh (RECONF_DOMAIN=64) | unchanged |
| 65 | (108) | lean_drive4 | research/load_balancing/sim/chain4.sh (LB_DOMAIN=65) | unchanged |
| 67 | – | phys (default) | masqiller_tests/harness_w.sh default | unchanged |
| 70–78, 81–93 | – | various | lanes/fixes/fixes2/after/lev*/rtf*/pen/lev_drive/tip*/guard/slope*/lift/motor_diag/spin_gate/wind2/verify_bullet/vision/slip(87)/planning(88) | unchanged |
| 95 | – | wind95 | masqiller_tests/windfix/run95.sh, run96.sh | unchanged |
| 96 | – | yospen* / imu96 | harness_yos.sh default, yos_queue*.sh, yospen/run_queue3.sh, yospen_runs.sh, imu_check | unchanged |
| 97 | – | rq2 | research/rq2_pilot/rq2_harness.sh default | unchanged |
| 98 | – | mount_* / rtfopt_* / yos98 | mount_study/sim/run_mount.sh, rtf_opt/harness_rtf.sh, planning/yosgate_probe | unchanged |
| 100 | – | regress_* | masqiller_tests/regress (run_regress.sh, rlib.py) | unchanged |

- **Free IDs in 1–100 after this:** 2–20, 30, 39–41, 43–49, 59–63, 68, 69, 79, 80, 94, 99.
- **Pre-existing IDs ≤100 that several campaigns share** (91: slope*/lift/motor_diag; 92: spin_gate/wind2/lift2; 96; 98; 89; 87; 81–83; 73) were left as they were. These scripts run one at a time by design, so the shares were not changed.

## PENDING — edit after the script exits (bash reads scripts incrementally; these were executing at 15:56)
1. `masqiller_tests/stab101/harness.sh` (executing for fault_tolerant_3wheel/run_fault.sh):
   - change 101 → 21 in the comment on line 3;
   - line 11: `export ROS_DOMAIN_ID=101` → `21`;
   - line 21: the cleanup grep `^ROS_DOMAIN_ID=101$` → `21`.
   - **Edit only after the fault study has finished** (fault_resume.sh / run_fault.sh). Changing it between its runs would move them to a new domain in the middle of the study, which is harmless for isolation.
   - Also update the comment-only "domain 101" lines in `stab101/fault_resume.sh` and `research/fault_tolerant_3wheel/sim/run_fault.sh` (both executing now).
2. `fastsim/gz/run_rough_set2.sh` (executing): `export DOM=103` → `export DOM=23`.
3. `research/load_balancing/sim/lb_harness.sh` (executing under chain4.sh with LB_DOMAIN=65): `DOMID=${LB_DOMAIN:-108}` → `${LB_DOMAIN:-29}`, and fix the comments on lines 3 and 12.
4. `research/reconfig_bt/harness2.sh` (executing under rerun5.sh with RECONF_DOMAIN=64): `DOM=${RECONF_DOMAIN:-111}` → `${RECONF_DOMAIN:-34}`, and fix the comments on lines 3, 4 and 9.

**How to apply:** use temp file + `chmod --reference=orig tmp` + `mv`. Back up first to `results/<name>.pre_domain` (stab101_harness.sh, fastsim_run_rough_set2.sh, lb_harness.sh, reconfig_harness2.sh).

## Host-level alternative (needs sudo; NOT applied)
Either of these takes the DDS range out of the kernel's auto-bind pool:
- `sudo sysctl -w net.ipv4.ip_local_port_range="40000 60999"`, and persist it in /etc/sysctl.d/. This frees 32768–39999 and makes domains up to 130 safe.
- Or reserve just the ports in use: `net.ipv4.ip_local_reserved_ports = 32650-33149,34400-35399` (etc.).

Either one also protects the fixed SIL UDP port 47112 (sil_run.sh `SIL_UDP`), which sits inside the current ephemeral range.

## Backups of edited files
In `masqiller_tests/results/*.pre_domain`. Names carry a prefix to tell apart files that share a basename, e.g. `loc_harness.sh.pre_domain`, `steer_enc_harness.sh.pre_domain`, `sysid_harness.sh.pre_domain`, `reconfig_harness.sh.pre_domain`, `timing_harness.sh.pre_domain`, `calib_common.sh.pre_domain`, `fw_sil_run.sh.pre_domain`, `nav_run.sh.pre_domain`, `a7_run.sh.pre_domain`.

## 12 Dec: planning/harness.sh PLAN_DOMAIN (default 88)
Parallel planning campaigns: planner follow-up agent PLAN_DOMAIN=39 PART=plan2; RoboTerrain Maze/Inspection/Island gate agent PLAN_DOMAIN=43 PART=plan3. 88/plan1 stays with bundle/planner_resume.sh.
