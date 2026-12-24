# masqiller papers: topic choice, literature gap, experiment plan

Written 24 Dec 2026, 22:20-23:30, by the paper agent. Everything here is **simulation** unless it says otherwise. The
drive motor (TT GM37-555PM 12 V 250 rpm, 1:19) is **unbenched**: all its numbers are datasheet values.
Nothing is guaranteed. This plan tries to give the best realistic odds.

Files in this folder:

| Path | What |
|---|---|
| `PLAN.md` | this file |
| `recon_escape/` | Paper A draft (IEEEtran LaTeX, `main.tex`, `refs.bib`, class + bst included) |
| `motor_agnostic_rl/` | Paper B draft (same layout) |
| `figs/` | figures, PDF (vector) + PNG, IEEE column sizes, validated colour-blind-safe palette |
| `tables/` | tables, CSV + Markdown; `SOURCES.json` lists the input files |
| `scripts/make_tables_figs.py` | regenerates every table and figure from the result files (no simulation) |
| `refcheck/` | Crossref / arXiv verification output, `refs_master.bib` |
| `latex_support/` | IEEEtran.cls v1.8b + IEEEtran.bst from CTAN |

`pdflatex` is **not installed** on this laptop (`which pdflatex` gives nothing; no TeX Live). Neither draft has been
compiled. Both use only standard packages (graphicx, amsmath, booktabs, url, cite, xcolor) and should compile with
`pdflatex main && bibtex main && pdflatex main && pdflatex main` on any TeX Live, or on Overleaf.

---

## 1. Decision

| | Paper A (main) | Paper B (quick) |
|---|---|---|
| Short name | `recon_escape` | `motor_agnostic_rl` |
| Working title | *Lift, Don't Push: Motor-Aware Reconfiguration and Lift-Driven Wheel Extraction for a Variable-Track Swerve Rover* | *Train Before You Buy: Actuator-Class Randomisation Lets a Small Rover Pick Its Drive Motor After Policy Training* |
| Core claim | When the drive motors are the bottleneck, a reconfiguration policy that **derives its feasibility limits from the motor model** and an extraction controller that makes the **lift actuators do the vertical work** succeed where rolling strategies fail; the right strategy depends on the motor and can be chosen from the motor model. | One PPO policy trained over a randomised distribution of DC gearmotor classes (330 rpm 520-can to 555-can) matches or beats per-motor scripted controllers on every class, so the motor can be chosen (or replaced) after training. |
| Venue | **IROS 2027** (Florence), paper deadline **1 Mar 2027**. If a real-robot pothole + slope test is done by mid-Feb: submit as **RA-L with the IROS option** (same deadline). Fallback: ICRA 2028 (deadline ~mid-Sep 2027) or J. Field Robotics with field data. | A **workshop at ICRA 2027** (Seoul, 24-28 May 2027) on sim-to-real / robot learning / field robotics. Workshop list is announced ~31 Jan 2027; workshop paper deadlines are usually 6-10 weeks before the conference (verify each CfP). Usually 2-4 pages, often non-archival, so the work can later be folded into Paper A or a journal. |
| Evidence today | Gazebo pilot, n = 1 per cell: lift-tripod escape 3/3 on 30-60 mm potholes with the weak 330 rpm motor where the rolling chain escaped 1/3. Motor-derived climb limits (model). Mixed-course pilots (330 rpm, all modes failed: drive-limited). | fastsim PPO, 240 fixed scenarios, 1 seed: slip recovery 225/240 vs heuristic 182/240; slope climb 126/240 vs 104/240; per-motor table. |
| What is missing | n >= 20 per cell, the GM37-555 rows, ablations, ditch crossing, course study, MuJoCo learned-vs-scripted, real robot. | >= 5 seeds, specialist baselines, held-out motor (the GM37 itself is outside the training range), per-episode paired stats, MuJoCo transfer. |
| Honest odds | Sim-only: low-to-moderate (I would guess ~20-30 %). With even a small real-robot pothole/slope validation: moderate (around the venue base rate, ~35-45 %). These are judgements, not data. | High for a workshop if the seeds/specialists are added (workshops accept most competent submissions; I found no published rate to cite). |

Why not the alternatives (short):
- **RTF / ROS 2 performance note** (2x from /clock throttling + EventsExecutor): useful and nearly done, but a known
  engineering fix with little research novelty; better as a ROSCon 2027 talk or a short JOSS paper for
  `masqiller_sim_perf` (needs a public repo with history). Kept as Paper B's backup (Section 6).
- **Vegetation traversability / inverted L2 lidar / camera classifier**: still in progress, crowded area
  (Frey et al. RSS 2023, Castro et al. ICRA 2023, Číhala et al. 2026), no results yet. Not for 1 Mar.
- **Anticipatory vs reactive 2x2 study**: crowded (Miki 2022, Číhala 2025/2026) and needs the perception fixes. A
  reduced version lives inside Paper A (E4).

---

## 2. Literature check (closest prior work, judged honestly)

All references below were verified on 24 Dec 2026 against Crossref DOI metadata or the arXiv API
(`refcheck/crossref1.txt`, `refcheck/arxiv1.txt`); the earlier `research/LIT_CHECK.md` (10 Dec) covers more detail on
RQ1-RQ3. No citation was invented. Two items are not peer-reviewed and are marked: the VIPER slides (NASA NTRS
presentation) and the ESA sand-trap image release.

### 2.1 Reconfigurable / variable-geometry rovers (Paper A)

| Work | What it does | Gap left for us |
|---|---|---|
| Wilcox et al., ATHLETE, *J. Field Robotics* 24(5), 2007, doi:10.1002/rob.20193 | Wheel-on-leg; lifts and steps wheels over what they cannot roll over | Large, strong legs; no motor-limited drive; no swerve track width |
| Wettergreen et al., Scarab, *IJRR* 29(12), 2010, doi:10.1177/0278364910370217; Moreland et al., inching, IEEE Aerospace 2011, doi:10.1109/AERO.2011.5747265; Creager et al., push-pull extrication, *J. Terramech.* 57, 2015, doi:10.1016/j.jterra.2014.12.001 | Variable wheelbase/height; inching and push-pull to extricate from soft soil | Fore-aft symmetric gaits on granular soil; no single-corner geometric traps |
| Patel et al., ExoMars locomotion, *J. Terramech.* 47(4), 2010, doi:10.1016/j.jterra.2010.02.004; ESA 2021 sand-trap escape (image release, not peer-reviewed) | Wheel walking | Six-wheel deployment legs; no track width |
| Shrivastava et al., *Sci. Robotics* 5(42), 2020, doi:10.1126/scirobotics.aba3499 (RP15/VIPER-predecessor kinematics) | Per-appendage lift + sweep + spin escapes granular slopes | Granular slopes; no motor-capability reasoning |
| Bouton & Gao, MARCEL, *JFR* 40(6), 2023, doi:10.1002/rob.22188 | Actuated chassis, single-wheel lift by load transfer; compares crawl/inchworm/wheel-walk | Closest mechanism for single-wheel lift; fixed track; no swerve steering of the free wheels; no motor-aware selection |
| Bouton et al., ERNEST, arXiv:2606.06790, 2026 (preprint) | End-to-end RL for an active-gimbal-suspension rover; lifts a rear wheel onto a trap | Learned, perceptive; fixed track; steering unused; no hand-designed active baseline |
| Fong, VIPER slides, NTRS 20250004148, 2025 (presentation) | 4 corners with actuated suspension, steer and drive; "inchworm" and "wheel walking" modes listed | Same DoF set as masqiller except track width; no published method for single-wheel extraction |
| Cordes et al., SherpaTT, *JFR* 35(7), 2018, doi:10.1002/rob.21808; Reid et al., MAMMOTH, *JFR* 37(5), 2020, doi:10.1002/rob.21894 | Actively articulated suspension; footprint/height planning with reconfiguration energy | Large platforms; strong drives |
| Iagnemma et al., *Auton. Robots* 14(1), 2003; Grand et al., *IJRR* 23(10-11), 2004; Freitas et al., *JFR* 27(2), 2010; Inotsume et al., *JFR* 30(6), 2013 | Reconfigure posture for tip-over stability / side slopes | 20-year-old idea: "widen on side slopes" is not novel |
| Wang et al., *IEEE/ASME T-Mech* 31(3), 2026, doi:10.1109/TMECH.2026.3656265; Zhao et al., ODD, *RA-L* 10(6), 2025, doi:10.1109/LRA.2025.3564207; Kleinow et al., SPIE PC12124, 2022 (presentation only) | Online track-width regulation (wheel-legged); reconfigure while driving (flat); variable-width ground robot | No motor-limited feasibility; no recovery |
| Promit et al., arXiv:2610.24827, IROS 2026 SRW (workshop) | Learned recovery from granular entrapment, 62.5 % vs 7/32 best scripted, sim only, 5 seeds | Granular; no geometric potholes; no lift actuators |
| Gonzalez et al., *JFR* 35(2), 2018, doi:10.1002/rob.21736 | Slip / immobilisation detection from proprioception | Detection only |

**Gap (as far as these searches found):** (1) no paper derives the reconfiguration policy's feasibility limits
(climb, step, recovery choice) *from an actuator model* of the drive motors, and none reports how the best strategy
changes with the drive motor; (2) no paper does single-corner extraction from rigid potholes on a swerve base by
leaning onto a tripod with the lifts, gating on a proprioceptive clearance estimate, and pulling with the three free
wheels steered to one rigid-body translation. **Not novel and must not be claimed:** lifting a stuck corner
(RP15, MARCEL, ERNEST, VIPER), widening for side-slope stability (Iagnemma, Grand, Freitas), learned recovery
(Promit 2026). Novelty is therefore **moderate**; the paper wins on the clear actuator-capability story and on a
rigorous factorial evaluation over motor classes.

### 2.2 Learned recovery / wheel walking with RL (Paper A, E5)
ERNEST (arXiv:2606.06790) and Promit et al. (arXiv:2610.24827) are the closest. Číhala et al. (arXiv:2503.14389,
arXiv:2610.13838) give fair-comparison and mapless anti-stuck flipper control for tracked robots. Lee et al.
*Sci. Robotics* 9(89), 2024 (wheeled-legged RL). Gap: no learned single-corner extraction compared head-to-head with
a lift-based scripted controller across drive-motor classes on a variable-track swerve rover.

### 2.3 Actuator / motor domain randomisation (Paper B)
| Work | Relation |
|---|---|
| Tobin et al., IROS 2017, doi:10.1109/IROS.2017.8202133; Peng et al., ICRA 2018, doi:10.1109/ICRA.2018.8460528 | Domain / dynamics randomisation |
| Tan et al., RSS 2018, doi:10.15607/RSS.2018.XIV.010; Hwangbo et al., *Sci. Robotics* 4(26), 2019 | Actuator models for sim-to-real |
| Yu et al., UP-OSI, RSS 2017, doi:10.15607/RSS.2017.XIII.048; Kumar et al., RMA, RSS 2021, doi:10.15607/RSS.2021.XVII.011 | Universal policies / online adaptation incl. motor-strength randomisation (RMA) |
| Chen et al., Hardware-conditioned policies, NeurIPS 2018 (arXiv:1811.09864); Feng et al., GenLoco, CoRL 2022 (PMLR 205); Bohlinger et al., URMA, CoRL 2024 (PMLR 270) | One policy over many robots / morphologies |
| Schaff et al., ICRA 2019, doi:10.1109/ICRA.2019.8793537 | Joint design-and-control optimisation |

**Gap:** randomising motor strength is standard (RMA). What is not reported (searches found nothing) is the
*hardware-procurement* framing on a wheeled rover: randomise over **discrete motor classes spanning a ~20x stall-torque
range**, then quantify (a) the generality cost vs per-motor specialists and (b) zero-shot performance on a motor
chosen *after* training (here the GM37-555PM is genuinely outside the training range). Novelty: **modest**, right
for a workshop.

### 2.4 Vegetation traversability (not chosen now)
Frey et al., RSS 2023, doi:10.15607/RSS.2023.XIX.054; Castro et al., ICRA 2023, doi:10.1109/ICRA48891.2023.10160856;
Číhala et al. arXiv:2610.13838 (log hidden in grass). Crowded; our percentile-ground + camera + proprioceptive
confirmation is sensible engineering but would need real data to be publishable.

### 2.5 ROS 2 / Gazebo simulation performance (backup)
Macenski et al., *Sci. Robotics* 7(66), 2022, doi:10.1126/scirobotics.abm6074; Kronauer et al., MFI 2021,
doi:10.1109/MFI52462.2021.9591166 (ROS 2 latency overhead); Koenig & Howard, IROS 2004,
doi:10.1109/IROS.2004.1389727; Collins et al., *IEEE Access* 2021, doi:10.1109/ACCESS.2021.3068769. Our finding (every
rclpy node pays ~0.6 CPU-s per sim-s just to process a 1 kHz /clock) is practical; I found no paper that quantifies it,
but it is a ROSCon-style contribution.

### 2.6 Venue facts (with sources)
| Venue | Acceptance | Source | Deadline |
|---|---|---|---|
| IROS 2026 | 1,585 / 4,947 = ~36 % | OMRON SINIC X news (https://www.omron.com/sinicx/en/activity/news/omron-sinic-x-to-present-five-research-papers-at-iros-2026-top-tier-conference-in-the-field-of-robotics/); Purdue MARS Lab news (same 36 %) | IROS 2027: 1 Mar 2027 (IEEE RAS events calendar; mldeadlines.com lists 2 Mar 07:59 UTC). Verify on the official site. |
| IROS 2025 | 1,991 / 4,306 = 46.2 % main track (unverified secondary: GitHub wiki "Heungwoo/research") | https://github-wiki-see.page/m/Heungwoo/research/wiki/IROS-2025 | - |
| ICRA 2026 | ~35 % (5,088 submissions per the official site; ~1,800 accepted per Bohrium/TechTimes; one page says 1,882 = 38 %) | https://2026.ieee-icra.org/announcements/page/2/ ; https://www.bohrium.com/en/blog/icra-2026-papers-to-read/ | ICRA 2027 paper deadline passed (15 Sep 2026); journal-transfer deadline 31 Dec 2026 (https://2027.ieee-icra.org/announcements/call-for-technical-papers/) |
| RA-L | 41 % (2019), 38 % (2021), accept decisions / all decisions | IEEE RAS RA-L FAQ, https://ieee-ras.org/publications/ra-l/faq | rolling; IROS option ~1 Mar |
| Workshops (ICRA 2027) | no published rate found | - | per workshop, typically Mar-Apr 2027 |

---

## 3. Paper A: experiment plan (`recon_escape`)

### 3.1 Claims to test (each has a falsifiable hypothesis)
- **C1 (motor-aware limits are right):** the climb limit predicted by `climb_limit_from_motor` matches the measured
  limit in Gazebo and MuJoCo within 2 deg (or the stated grip cap) for every motor class. *H1: |predicted - measured|
  <= 2 deg in >= 80 % of motor x speed cells.*
- **C2 (lifts beat wheels when wheels are weak):** for single-corner potholes deeper than the motor-specific rolling
  limit, the lift-tripod escape succeeds significantly more often than every rolling strategy. *H2: success(tripod) -
  success(best rolling) >= 0.3, McNemar p < 0.05, for the 330 rpm and 107 rpm motors at P45/P60.*
- **C3 (motor-aware selection):** choosing rolling vs tripod from the motor model gives the best of both: no worse
  than the better single strategy in every cell, and faster than always-tripod where rolling works. *H3: selector
  success >= max(single) - 0.05 in every cell; median time lower than always-tripod where rolling succeeds.*
- **C4 (anticipation + motor awareness on a course):** on randomised mixed courses, the anticipatory motor-aware
  policy completes more runs with fewer tip-margin violations and fewer false refusals than reactive, fixed and
  motor-unaware variants. *H4: completion rate higher than every baseline, Wilson intervals non-overlapping or
  McNemar p < 0.05 on paired course seeds.*
- **C5 (optional, if MuJoCo RL lands): learned vs scripted.** Report honestly whichever wins.

### 3.2 Experiments

Common protocol for every experiment:
- **Seeds and pairing:** every trial has a recorded scenario seed. All strategies run on the *same* seeds
  (paired design), so McNemar's exact test applies to success and Wilcoxon signed-rank to time/energy.
- **Randomisation per trial:** approach heading +-10 deg, lateral offset +-30 mm, approach speed 0.08-0.15 m/s,
  ground mu x0.8-1.2, SoC 0.6-0.95, payload 0-1 kg. Seeds 1000-1019 (n = 20) for Gazebo, 1000-1199 for MuJoCo.
- **Success** (ground truth, identical for every strategy, as in `sw_trials.py`): all four wheel centres outside
  the trap and on the deck (|z - deck - R| < 12 mm) for 1 s, |roll|, |pitch| < 6 deg, within the budget (75 s).
- **Metrics:** success; time to escape; energy above idle (battery energy minus 22 W x t, J) **and** total energy;
  peak roll/pitch; minimum tip margin; peak motor current; peak lift force; number of re-postures; wall/sim time.
- **Statistics:** Wilson 95 % CI per cell; McNemar exact (paired) for strategy contrasts; median with 10 000-sample
  bootstrap 95 % CI for time and energy; Holm correction across the planned contrasts.
- **Sample size:** n = 20 per Gazebo cell detects a 0.45 difference in paired success (e.g. 0.9 vs 0.45) with power
  ~0.8; MuJoCo n = 200 per cell detects ~0.12. The pilot effect (3/3 vs 1/3) is large, so n = 20 is enough for C2;
  C3/C4 need the MuJoCo numbers for small differences.

| ID | Experiment | Factors | Strategies / baselines | n | Engine | Where / when |
|---|---|---|---|---|---|---|
| **E1** | Climb-limit validation | motor {330, 107enc, GM37-250, GM37-160 opt.} x speed {0.1, 0.3, 0.5} m/s x grade 0-36 deg step 2 deg (bisection ok) | prediction vs measured | 3 reps per cell | MuJoCo (fast) + Gazebo spot check (GM37 at 0.1/0.3 m/s) | MuJoCo tonight on laptop 2 (CPU minutes); Gazebo later |
| **E2** | Single-corner pothole escape (headline) | motor {330, 107enc, GM37-250} x trap {P30, P45, P60, P80 (deeper than r = 40 mm x 2), SOFT pocket} | (a) rolling chain = current mission_bt (reverse, push-pull, unload+reverse, traction vector); (b) reverse only; (c) push-pull only (Creager/Scarab-style); (d) **lift-tripod (ours)**; (e) ours w/o ORIENT; (f) ours w/o h_rel+lean gate (pull after fixed 6 s); (g) ours w/o outward exit angle (pure retrace); (h) **motor-aware selector**; (i) learned MuJoCo policy (MuJoCo only) | Gazebo n = 20 per cell for (a), (d), (h) on all cells; (b), (c), (e)-(g) n = 20 on P45/P60 with GM37 + 330 only. MuJoCo n = 200 for all | Gazebo (headline), MuJoCo (all) | Gazebo: start tonight with (a)/(d) GM37 rows already running, then reps; MuJoCo after training ends |
| **E3** | Transverse ditch crossing | motor {330, GM37} x width {80, 120, 160, 200, 250} mm x depth {30, 60, 80} mm | (a) drive through at policy speed; (b) policy raise + drive (current); (c) lift-walk (sequential corner lift with lifts / width, scripted, if implemented); (d) learned (MuJoCo `ditch` task) | Gazebo n = 10 per cell on a reduced grid (width {120, 200} x depth {60}); MuJoCo n = 200 full grid | Gazebo + MuJoCo | after E2 |
| **E4** | Anticipatory motor-aware reconfiguration on courses | course: seeded generator of the mixed course (gap 0.52-0.70 m, rock 40-80 mm, side slope 10-25 deg, ditch 80-180 mm, uphill grade 5-20 deg) + one Yosemite road segment; motor {GM37, 330} | (a) **anticipatory motor-aware (ours)**; (b) reactive (0.45 m reach); (c) fixed home; (d) fixed narrow-high; (e) ours with motor limits OFF (climb_max fixed 30 deg, no climb_limited flag); (f) ours without speed governor | 10 course seeds x 6 modes x 2 motors = 120 runs (each ~10-20 min wall at RTF 0.3) | Gazebo, with the RTF opt-ins (clock 200 Hz + EventsExecutor) **after** the RTF agent shows the trajectory is unchanged | later (after the policyfix, grass and passage fixes land) |
| **E5** | Learned vs scripted (MuJoCo multi-task) | 8 tasks x motor {555-class 70 %, 330, 107enc} | scripted Baseline (tasks_env.Baseline, incl. stuck_escape) vs PPO generalist | 200 episodes per task on a held-out seed; 3 training seeds minimum (5 preferred) | MuJoCo | after the current run; extra seeds need ~1 night each on laptop 2 |
| **E6** | Sim-to-sim consistency | E2 cells P45/P60 x {330, GM37} x {(a), (d)} | same scripted controllers in Gazebo and MuJoCo | from E2 | both | free from E2 |

Ablations covered: ORIENT, clearance gate, exit direction (E2 e-g); motor awareness and governor (E4 e-f);
lookahead (E4 b). Each ablation answers one reviewer question ("is the gate needed?", "is the motor model doing
anything?").

### 3.3 Required real-robot validation (future work, needed for RA-L / journal)
1. **Motor bench test** (`a5/BENCH_PROCEDURE.md`, `fit_motor.py`): no-load speed and current, stall torque
   (lever + scale), torque-speed line at 3 voltages, gearbox back-drive; paste the `bench_fit` variant, re-run E1
   predictions. Without this, every motor number in both papers stays "datasheet, unbenched".
2. **Lift force / speed check**: 400 N, 12 mm/s claimed; measure at full robot weight on one corner.
3. **Pothole rig**: plywood deck with 30 / 45 / 60 mm square holes; 10 trials per strategy (a), (d), (h) with the
   GM37 motors; video + IMU + joint logs; success by the same criterion (measured with a ruler / overhead camera).
4. **Slope board**: 5-25 deg in 5 deg steps, 0.1 / 0.3 m/s, 3 trials each, to validate C1.
5. **Field run** (for JFR later): 200 m mixed route, 3 runs per mode (a) and (b) of E4.
Minimum to change the odds for IROS: items 1 + 3 (two weekends of work once the robot is assembled).

### 3.4 Timeline to 1 Mar 2027
- 24-31 Dec: E2 Gazebo (a)/(d)/(h) all cells n = 20; MuJoCo training ends, E1 + E5 evals; figure pipeline.
- Jan wk 1-2: E2 ablations, E3, E6; draft Results.
- Jan wk 3-4: E4 (after the stack fixes); bench test of the motor if the hardware is ready.
- Feb wk 1-2: pothole rig + slope board on the real robot (if possible); internal review.
- Feb wk 3-4: polish, video, submit by 28 Feb (one day margin).

---

## 4. Paper B: experiment plan (`motor_agnostic_rl`)

### 4.1 Claims
- **B-C1:** a motor-randomised generalist is within 5 pp of a per-motor specialist on each specialist's own motor
  (small generality cost) and much better than a specialist on the other motors.
- **B-C2:** the generalist beats the scripted heuristic on every motor where the task is physically possible
  (slip: all three; slope: 107enc and 555 class; the 330 rpm motor cannot climb above ~3-4 deg at all, so the slope
  task is infeasible for it: report that as a physical limit, not a policy failure).
- **B-C3 (procurement):** zero-shot on motors chosen after training, including one outside the training range
  (GM37-555PM 250 rpm, 19.3 kg cm), performance is within 5 pp of the best in-range class, or the failure is
  explained by the physics.

### 4.2 Experiments (fastsim lite; MuJoCo for transfer)

| ID | What | Detail | n / seeds | Compute | When |
|---|---|---|---|---|---|
| B1 | Generalist, more seeds | `ppo_masq.py --task slip` and `--task slope`, seeds 0-4 (seed 0 = existing run), same budget (slip 0.6 h plateau; slope stop at 25M steps where it peaked, and keep every eval checkpoint) | 5 seeds x 2 tasks | ~10 runs x 1 h x 2 threads | **tonight** on laptop 2 if cores allow |
| B2 | Specialists | same, `motor_class` fixed to each of m330 / m107enc / m555 (no motor DR, other DR on) | 3 motors x 2 tasks x 3 seeds (5 if time) | 18-30 runs x ~1 h | tonight / tomorrow night |
| B3 | Held-out test set | new scenario seed (e.g. 20261225) NOT used for checkpoint selection; 1000 episodes per motor class; per-episode CSV (scenario id, motor, success, return, metric) so McNemar can pair policies | every checkpoint above + heuristic + zero | minutes per policy | after B1/B2 |
| B4 | Motors after training | evaluate (no retraining) on fixed motor variants: `gm37_555pm_12v_250rpm_enc` (sim default; OUTSIDE training range), `gm37_555pm_12v_160rpm_enc`, `ga37_555_12v_200rpm_enc`, `jgb37_520_12v_200rpm`, `jgb37_520_12v_330rpm_eta06`; driver VNH5019 | 1000 episodes each | minutes | **tonight** (cheapest, most important) |
| B5 | Sim-to-sim | `replay_mj.py --headless` on the B1 generalists and B2 specialists, 100 episodes per motor | 100 / motor | ~1 h | after B1 |
| B6 | Observation ablation (optional) | generalist with the motor class one-hot in the observation (privileged) vs history-only (ours): does the 2-frame history infer the motor? | 3 seeds | ~6 runs | if time |

Statistics: per-seed success on the held-out set; mean over seeds with a 95 % stratified-bootstrap CI and the
interquartile mean (Agarwal et al., NeurIPS 2021); McNemar on per-episode pairs (generalist vs heuristic, generalist
vs specialist) pooled over seeds with a seed-stratified test, or reported per seed. Checkpoint selection on the
training eval set (seed 12345) **only**; all reported numbers on B3's held-out seed (removes the selection bias in
the current numbers, which are reported on the selection set).

### 4.3 Real-robot validation (future)
Slip patch (wet plywood / tarp) and slope board with the GM37 motors, policy on the Jetson (`best_policy.npz` numpy
actor), 20 trials per task vs the heuristic. Plus the bench fit of the motor, then B4 with the `bench_fit` variant.

---

## 5. Requests for the other agents (exact specs; please route)

### R1. RL / fastsim agent (laptop 2, or here when cores free): **highest value per CPU-minute**
1. **Held-out motor eval (B4), tonight, minutes.** Write a new script `fastsim/rl/eval_heldout.py` (do not edit
   `ppo_masq.py`): load `~/rl_runs/{slip,slope}/best_policy.npz` **and** `latest.pt`, and the slope checkpoint from
   ~21:31 (the 47.5 % peak) if it is on laptop 2; build `R.TASKS[task](n_envs=1000, randomize=True,
   seed=20261225, motor_class=<cls>, auto_reset=False)` with a new fixed-variant option that sets the four motors
   from `motor_model.yaml` variant constants (via `MP.motor_constants`) instead of `motor_spec` sampling; variants:
   `gm37_555pm_12v_250rpm_enc`, `gm37_555pm_12v_160rpm_enc`, `ga37_555_12v_200rpm_enc`, `jgb37_520_12v_200rpm`,
   `jgb37_520_12v_330rpm`, `jgb37_520_12v_107rpm_enc`, `jgb37_520_12v_330rpm_eta06`; driver VNH5019 (and a second
   pass with L298N for the 330); keep eta / c_rr / grip / payload DR on. Score the policy, the heuristic and zero
   action on identical seeds. Output `fastsim/rl/heldout_<task>.csv` with one row per episode: task, policy,
   checkpoint, variant, driver, scenario_idx, seed, success, tipped, return, metric, length, eta_scale, c_rr, mu,
   payload, soc. Plus `heldout_<task>_summary.json`.
2. **Seeds (B1):** seeds 1-4 for slip and slope generalists, same config, `--seed` flag if present (add a new
   launcher, not an edit, if the flag is missing). Save evals every 40 updates and keep every eval checkpoint
   (`snap_<update>.pt`) so the slope decline can be studied. Slope: budget to 25M steps.
3. **Specialists (B2):** same, with `motor_class` in {'m330', 'm107enc', 'm555'}, seeds 0-2 (0-4 if time).
4. **Motor-aware scripted baseline (B7, fairness):** the current slope heuristic is a crab switchback hard-wired to a
   ~4 deg effective grade (designed for the 330 rpm motor), so it wastes a strong motor. Add (new file, e.g.
   `fastsim/rl/heuristic_motoraware.py`) a variant that sets the switchback grade to
   `0.8 * climb_limit_from_motor(variant, v=0.3)` capped at the board angle, using the true motor constants
   (privileged). Score it with `eval_heldout.py` next to the PPO policy. Reviewers will ask for this.
5. Then run `eval_heldout.py` on every B1/B2 final + best checkpoint (B3).
6. Report wall time, steps, sps per run, and any NaN skips.

### R2. Gazebo stuck-wheel agent (domain 43) / test lead
1. Finish the current `run_555.sh` (GM37 rows), then **repetitions**: courses P30, P45, P60, plus a new **P80**
   lane (80 mm, deeper than 2r) if the world generator allows it, and SOFT; motors m330, m107enc, GM37 default;
   strategies `base` and `escape` (v3) and, once written, `select` (motor-aware selector: rolling chain first only
   if the motor model predicts rolling can climb the measured edge, else escape directly). n = 20 per cell with
   seeds 1000-1019 controlling: approach heading +-10 deg, lateral offset +-30 mm, V_APPROACH 0.08-0.15 m/s, mu
   x0.8-1.2 (if the world allows per-trial friction; otherwise fixed and say so), start SoC. Same CSV columns as
   `results.csv` + `seed`, `heading0`, `lat0`, `v_app`, `mu_scale`, `energy_above_idle_j`, `min_tip_margin`,
   `peak_lift_force_n`, `n_reposture`.
2. Ablations (after 1), GM37 and m330 only, P45 and P60, n = 20: `escape_noorient`, `escape_nogate` (pull after a
   fixed 6 s in TRIPOD), `escape_retrace` (exit_outward_deg = 0), `reverse_only`, `pushpull_only`. These are
   parameter variants of `stuck_escape.py`/the base chain passed from the rig; no edit of the controller under test
   is needed if the rig passes `params`.
3. Ditch (E3, reduced): widths 120 and 200 mm, depth 60 mm, motors m330 and GM37, strategies drive-through vs the
   current policy raise, n = 10.
4. Use the RTF opt-ins only if the RTF agent's validation shows unchanged trajectories; record `rtf_mode` per row.
   Estimated cost: E2 core grid 3 motors x 5 traps x 3 strategies x 20 = 900 trials x ~3 min = ~45 sim-hours;
   with 3 parallel sims and the 2x RTF fix, ~8 h wall. Ablations ~400 trials more.

### R3. MuJoCo agent (laptop 2)
1. When the multi-task run ends: `tasks_env.evaluate` with `n_per_task=200`, seed 4242 (held out; not the 777 used
   for checkpoint selection), for the PPO best checkpoint **and** the scripted `Baseline`; per-episode CSV (task,
   motor class, variant constants, hardness parameters such as hole depth / ditch width / grade, success, time,
   energy, peak tilt, min tip margin, peak lift force). This is E5 and the MuJoCo part of E2/E3.
2. **E1 (tonight if a core is free):** `validate_mj.py`-style bisection of the max climbable uniform grade for
   motors {jgb37_520_12v_330rpm, jgb37_520_12v_107rpm_enc, gm37_555pm_12v_250rpm_enc, gm37_555pm_12v_160rpm_enc} at
   wheel requests giving 0.1 / 0.3 / 0.5 m/s, asphalt mu 0.8, VNH5019, SoC 0.9, mass 14.96 kg (and 16.3 kg), 3 reps
   with different initial yaw (0, +-5 deg). Output `results/climb_ladder.csv` (motor, speed, mass, rep,
   max_grade_deg, mean_speed, peak_current). I compare it with `tables/motor_climb_limits.csv`.
3. **E2 in MuJoCo:** scripted `stuck_escape_ref` and the rolling chain on P30/P45/P60/P80/SOFT x 3 motors, n = 200
   per cell (seeds 1000-1199, same randomisation as R2), so E6 can compare with Gazebo.
4. Extra training seeds (2 more) if a night is free; report each seed separately.

### R4. RTF agent
Behavioural-equivalence check before any paper run uses the opt-ins: same seeded reconf course, base vs lean, 5 reps
each; report pose RMSE vs time, success, min tip margin, and RTF / CPU-s per sim-s mean +- SD. (Needed both to
trust faster paper runs and for the backup RTF note.)

### R5. Test lead
Freeze a tagged snapshot of the code used for each paper experiment (git SHA or tarball + md5 in the result CSV
header) so the numbers can be regenerated.

---

## 6. Backup short paper: ROS 2 / Gazebo RTF analysis
If Paper B's seeds fail or look weak: "Where the time goes in a ROS 2 + Gazebo field-robot simulation". Needs:
5 repeats x {base, EventsExecutor, +clock 200 Hz, +merged nodes} x {reconf world, Yosemite segment}; per-node CPU
breakdown; RTF vs number of rclpy nodes (synthetic: 1-20 idle nodes with one 20 Hz timer, /clock at 1 kHz);
trajectory equivalence (R4). Venue: ROSCon 2027 talk (CfP usually ~May-Jun) or JOSS with the
`masqiller_sim_perf` package once public.

---

## 7. Risks (honest)
1. **Sim-only.** Reviewers at IROS/RA-L discount sim-only rover papers; the motor is unbenched. Mitigation: E6
   sim-to-sim agreement, the bench fit, the pothole rig.
2. **The GM37 is strong** (motor-limited climb above the grip cap at low speed). With it, rolling may escape most
   potholes and the "lifts beat wheels" headline weakens. That is fine if framed as *motor-aware selection* (C3):
   the contribution is knowing *which* strategy, from the motor model. The draft is written that way.
3. **n = 1 pilot.** The current escape evidence is three trials. Do not quote rates until E2 runs.
4. **Escape fails with the 107 rpm motor** in the pilot (P45/P60, 0/2) while reverse succeeded: an important
   counter-example that the selector (C3) must handle; possibly a controller bug (body tipped back on the stuck
   wheel: pitch 26 deg). Needs investigation by the stuck-wheel agent before the reps.
5. **RL slope policy drifts** after its peak (47.5 % at 25M -> 35 % at 51M on laptop 2). Checkpoint selection on the
   same eval set inflates numbers. Fixed by B3 (held-out seed) and reporting all seeds.
6. **Training motor range** for the "555 class" (150-220 rpm, 3.3-8 kg cm) does not include the GM37 (250 rpm,
   19.3 kg cm). B4 turns this into a feature (held-out motor), but if the policy fails there, Paper B must say so.
7. **Code is moving** (grass, policyfix, passage fixes). Every result row must carry the code snapshot id (R5).
8. **Gazebo effort-filter artefact** (0.3 s) makes Gazebo optimistic on slopes (fastsim README). Use MuJoCo for
   E1 and say so.
9. **Deadline**: 9 weeks. E4 is the most fragile; if it slips, Paper A drops C4 and becomes a recovery-focused
   paper (C1-C3 + C5), which is still coherent.
