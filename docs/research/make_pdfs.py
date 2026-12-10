"""Build the two research PDFs. Run: python3 make_pdfs.py  (matplotlib only)."""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pdfkit_mpl import Doc, INK, MUTED, RULE, ACCENT, FAMILY, CW
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT = os.path.dirname(os.path.abspath(__file__))
DATE = "10 December 2026"
C1, C2 = "#3a6ea5", "#d9822b"          # blue / orange: CVD-safe pair


def style_ax(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(RULE)
    ax.tick_params(colors=MUTED, labelsize=7.5, length=0)
    ax.yaxis.grid(True, color="#eaeef2", lw=0.6)
    ax.set_axisbelow(True)


# ============================================================ research plan
def research_plan(path):
    d = Doc(path, "Masqiller research plan", f"Draft 2 · {DATE}")
    d.title_block(
        "Masqiller: research plan",
        "Terrain-adaptive track width, ride height and stuck-wheel recovery "
        "on a reconfigurable four-wheel swerve rover",
        f"Draft 2 · {DATE} · Built from ROADMAP.md, the simulation test report "
        "and the A10 validation courses. All references checked against arXiv or "
        "Crossref on 10 Dec 2026 (see LIT_CHECK.md).")

    d.callout("In one paragraph",
        "Masqiller is a 15 kg four-wheel swerve rover. It can change its track width "
        "(telescopic belt-cascade arms) and the height of each corner (lead-screw lifts), "
        "on top of sprung four-bar suspension. That makes three things possible that a "
        "normal rover cannot do: widen or narrow for the terrain, level its body on a "
        "slope, and unload one corner to free a trapped wheel while the other three "
        "steer freely. The plan asks five questions. The most novel is **RQ2, "
        "but only in a narrower form:** lifting a stuck corner is already published; steering "
        "the free wheels so their pull points out of the trap, inching sideways with the width, "
        "and detecting the trap with ToF sensors are not. The fastest to publish is **RQ5, the "
        "open-source engineering paper**. A model-based controller (Stage D) comes before vision and RL and is "
        "the baseline both must beat.")

    d.h2("1. The platform")
    d.table(["Degree of freedom", "Count", "Actuator and range"], [
        ["Body (free-floating)", "6", "x, y, z, roll, pitch, yaw"],
        ["Wheel drive", "4", "JGB37 DC gear motor; sim cap 15 rad/s ≈ 0.6 m/s (variant not yet known)"],
        ["Steering", "4", "NEMA17 stepper, ±90°, slewed at 2.7 rad/s"],
        ["Corner lift (ride height)", "4", "Self-locking T8×2 lead screw, 0–80 mm at 12 mm/s"],
        ["Track width", "1 (sim: 2)", "Belt cascade, +108 / −120 mm per side, 0.05 m/s"],
        ["Suspension springs (passive)", "4", "9.5 mm bump, 25 mm droop at the unloaded ride height"],
        ["Coupled, no own actuator", "19", "10 cascade stages, 8 four-bar arms, right arm = left arm"],
    ], [0.32, 0.12, 0.56])
    d.p("**Sensors:** L2 lidar, Intel RealSense D435i (depth + IMU), a body IMU and eight "
        "VL53L1X time-of-flight sensors that look at the ground around the chassis. "
        "**Mass:** 14.96 kg (CAD). **Wheels:** 80 mm diameter.")

    d.h2("2. Research questions")

    def rq(title, rows):
        d.h3(title)
        d.table(["", ""], rows, [0.19, 0.81], head_size=0.1) if False else \
            d.table(["Item", "Plan"], rows, [0.19, 0.81])

    rq("RQ1 · Terrain-adaptive width and height", [
        ["Question", "Does online width and height control, driven by the elevation map, "
         "raise the stability margin and the steepest side slope the rover can cross, "
         "at an acceptable energy cost?"],
        ["Hypothesis", "An adaptive policy keeps a larger minimum force-angle stability "
         "margin on side slopes than the best fixed configuration, and lets the rover cross "
         "steeper side slopes, for a measured energy cost per metre."],
        ["Method", "Stage D controller: live force-angle margin (Papadopoulos & Rey 1996) "
         "from the IMU, joint states and the CoG-vs-configuration table; width and height "
         "chosen from slope, roughness, step height and passage width."],
        ["Courses", "C2 side slope 10/15/20°, C1 slope ladder, C6 narrow gap, C9 rock garden, "
         "C9R Rubicon (sim only)."],
        ["Baselines", "Fixed wide, fixed narrow, 3 widths × 3 heights grid, reactive "
         "IMU levelling, static optimisation (Iagnemma et al. 2003)."],
        ["Metrics", "Minimum stability margin, peak roll and pitch, success rate, time, "
         "energy per metre (needs the A5 motor model), number of reconfigurations."],
        ["Evidence so far", "With the lifts fixed, the corner leveller holds the body at "
         "**1.2° pitch on an 11° Rubicon slope** (11.2° with it off) and cuts the spring "
         "spread from 32.4 to 9.7 mm."],
        ["Closest work", "Iagnemma et al. 2003; Grand et al. 2004; Cordes et al. 2018 (SherpaTT); "
         "Reid et al. 2020 (MAMMOTH: footprint and height planning with an energy cost); "
         "Wang et al. 2026 (online track-width control on a wheel-legged robot); Zhao et al. 2025 "
         "(ODD, spacing changed while driving); Kleinow et al. 2022 (a talk, not a paper)."],
        ["Novelty", "**Moderate.** Reconfiguring for stability is old, so frame it as \"when is "
         "reconfiguring worth it?\": a swerve base with continuous width and per-corner height, "
         "driven by the map, with a dynamic Nav2 footprint and a measured cost/benefit."],
    ])
    rq("RQ2 · Traction-vector extraction from geometric wheel traps (most novel)", [
        ["Question", "Can three free swerve wheels plus a lifted corner free one trapped "
         "wheel faster, and more often, than full reverse, push-pull or inching?"],
        ["Hypothesis", "Unloading the trapped corner with its lift, while the other three "
         "wheels steer so their combined traction points out of the trap (plus sideways inching "
         "with the width), beats lift-only and symmetric push-pull or inching on success rate "
         "and time to escape."],
        ["Detection", "Wheel slip against the EKF velocity, spring at full droop, a long "
         "downward ToF range and body roll (gate B5: flag a stuck wheel in < 0.5 s in sim). "
         "Using ToF ground clearance for this looks new; not yet checked exhaustively."],
        ["Courses", "C5 ditch escape 250 × 60 mm (also with the front axle already in), "
         "C8 stuck-wheel pit, C4 ditch crossing. Sweep depth 20–80 mm, width and friction."],
        ["Already done", "Lifting or unloading one corner while driving the others: NASA RP15 / "
         "Mini Rover (Shrivastava et al. 2020), MARCEL (Bouton & Gao 2023), ERNEST (Bouton et al. "
         "2026), VIPER's inchworm and wheel-walking modes. A learned escape policy with an "
         "entrapment detector: Promit et al. 2026 (sim only)."],
        ["What is new", "(1) Steering the three free wheels so their combined pull points out "
         "of the trap; (2) inching sideways with the telescopic width; (3) geometric traps on "
         "rigid ground (ditches, rock gaps), which Gazebo models truthfully; (4) detecting the "
         "trap with downward ToF sensors. No prior work found for any of the four."],
        ["Baselines", "Naive full reverse; symmetric push-pull or inching (Creager et al. 2015; "
         "Moreland et al. 2011); wheel-walking; lift-only (MARCEL / RP15 style); later a "
         "learned recovery policy."],
        ["Metrics", "Success rate, time to escape, energy, peak wheel torque, peak tilt; for "
         "the detector, time to detect and false-alarm rate. Grid: depth × width × friction × "
         "approach angle."],
        ["Limits", "Gazebo ground is rigid, so the sim covers geometric traps (holes, gaps, "
         "rock pockets) but not wheels dug into sand. Granular cases need real tests or a "
         "terramechanics simulator."],
    ])
    rq("RQ3 · Anticipatory vs reactive vs end-to-end reconfiguration", [
        ["Question", "Does predicting the terrain 1–3 m ahead (from the D435i and lidar) "
         "and reconfiguring before arrival beat reactive control and an end-to-end RL policy?"],
        ["Metrics", "Roll, pitch and slip spikes at terrain transitions; success; energy."],
        ["Baselines", "Reactive Stage D controller; end-to-end RL in the style of Bouton "
         "et al. 2026 (JPL ERNEST). ERNEST's policy does look ahead (a stereo elevation map), "
         "but has fixed width and wheelbase and no hand-designed baseline, which this RQ can supply."],
        ["Novelty", "**Crowded.** Perceptive vs blind is shown for legged robots (Miki et al. "
         "2022); fair-comparison benchmarks exist for tracked flipper robots (Číhala et al. 2025, "
         "2026), including a case where map-free beat map-based (a log hidden in grass). Still "
         "open: a 2×2 study (reactive vs look-ahead × model-based vs learned) for width and height."],
        ["Depends on", "Stage E (vision) and Stage G (RL in a fast simulator), so it comes last."],
    ])
    rq("RQ4 · A sim-fidelity benchmark for a reconfigurable rover", [
        ["Question", "How large is the Gazebo-to-real gap in tilt, slip and tip margin as "
         "width and height change, and how much does system identification plus "
         "randomisation close it?"],
        ["Method", "Run the A10 courses identically in sim and on the robot; report the "
         "Sim2Real Correlation Coefficient (Kadian et al. 2020) across configurations."],
        ["Assets", "The 1:1 Yosemite lidar world, the RoboTerrain suite, and ten canonical "
         "courses that exist in both sim and real."],
        ["Gaps found already", "Rigid ground; a soil model built for 150 mm wheels gives "
         "50–75 % slip for 80 mm wheels; an 8-bit heightmap with 19.6 mm height steps; a "
         "DART limit/servo ordering issue that froze the lifts until fixed."],
    ])
    rq("RQ5 · Open-source engineering paper", [
        ["Content", "Swerve ros2_control controller with module-flip optimisation; an "
         "elevation-map traversability layer for Nav2; mimic-joint followers for DART; "
         "the lift actuator model; the two terrain suites and the A10 courses."],
        ["Venue", "Journal of Open Source Software or a workshop paper. Soonest to finish, "
         "because most of the parts exist."],
    ])

    d.h2("3. How the work fits together")
    d.p("Each stage has gates with pass criteria. Autonomy is not built on a simulation "
        "that fails a gate, because it would learn the simulation's mistakes.")

    def stages(fig, rect):
        ax = fig.add_axes(rect)
        ax.set_xlim(0, 100)
        ax.set_ylim(0, 42)
        ax.axis("off")
        boxes = [("A", "Sim realism\ngates A1–A10", 8, 30, "#dfe9f3"),
                 ("B", "State estimation\n+ mapping", 30, 30, "#eef2f6"),
                 ("C", "Navigation\n(Nav2, omni)", 52, 30, "#eef2f6"),
                 ("D", "Reconfiguration\n+ recovery", 74, 30, "#fbe8d6"),
                 ("E", "Computer\nvision", 74, 8, "#eef2f6"),
                 ("F", "Real robot\n(Phases 7–9)", 52, 8, "#eef2f6"),
                 ("G", "RL\n(fast simulator)", 30, 8, "#eef2f6")]
        pos = {}
        for k, t, x, y, c in boxes:
            ax.add_patch(FancyBboxPatch((x - 9, y - 5.5), 18, 11,
                         boxstyle="round,pad=0.3,rounding_size=1.2",
                         fc=c, ec=RULE, lw=0.7))
            ax.text(x, y + 2.2, f"Stage {k}", ha="center", fontsize=7.5,
                    color=MUTED, family=FAMILY)
            ax.text(x, y - 2.0, t, ha="center", va="center", fontsize=7.6,
                    color=INK, family=FAMILY, linespacing=1.1)
            pos[k] = (x, y)
        for a, b in [("A", "B"), ("B", "C"), ("C", "D"), ("D", "E"), ("E", "F"), ("F", "G")]:
            (x1, y1), (x2, y2) = pos[a], pos[b]
            if y1 == y2:
                dx = 9.6 if x2 > x1 else -9.6
                s, e = (x1 + dx, y1), (x2 - dx, y2)
            else:
                s, e = (x1, y1 - 6), (x2, y2 + 6)
            ax.annotate("", xy=e, xytext=s,
                        arrowprops=dict(arrowstyle="-|>", color=MUTED, lw=0.9))
        labels = [("RQ4", 8, 19.5), ("RQ1 · RQ2", 74, 19.5), ("RQ3", 52, 0.5),
                  ("RQ5 draws on A–D", 92.5, 41)]
        for t, x, y in labels:
            ax.text(x, y, t, ha="center", fontsize=7.6, color=C2 if "RQ" in t else MUTED,
                    family=FAMILY, fontweight="bold")
    d.figure(150, stages, "Figure 1. Stages of the roadmap and where each research "
             "question gets its evidence. Stage D (orange) is the heart of the robot and "
             "the baseline for vision and RL. RQ4 runs alongside every stage.")

    d.h2("4. Validation courses (A10)")
    d.p("The same courses are built in simulation and on the real robot, so every claim "
        "can be checked against hardware. Dimensions, repetitions and pass criteria are in "
        "docs/VALIDATION_COURSES.md; the sim world is worlds/validation/validation_courses.sdf.")
    d.table(["Course", "Variants", "Feeds"], [
        ["C0 Flat baseline", "—", "A3, A5 baseline, B1 odometry"],
        ["C1 Slope ladder", "5, 10, 15, 20, 25°", "A5, A6, A3"],
        ["C2 Side slope", "10, 15, 20°", "A7, A6 lateral, **RQ1**"],
        ["C3 Steps", "30, 45, 60, 75 mm", "A5, A2; 60 mm design target"],
        ["C4 Ditch crossing", "120 × 60 mm", "A2, A6, B5"],
        ["C5 Ditch escape", "250 × 60 mm; front axle already in", "D4, **RQ2**, A5"],
        ["C6 Narrow gap", "450, 500, 560 mm", "Width, dynamic footprint, **RQ1**"],
        ["C7 Low-μ / loose patch", "Crossing; on-patch manoeuvres", "A6"],
        ["C8 Stuck-wheel pit", "Drive in; wheel already in", "D3, D4, **RQ2**, B5"],
        ["C9 Rock garden", "Rubicon surrogate", "A6, A7, A2, B5"],
        ["C9R Rubicon segment", "Sim only (regression)", "Sim regression"],
    ], [0.28, 0.36, 0.36])

    d.h2("5. Threats to validity, and how each is handled")
    d.table(["Threat", "Handling"], [
        ["Rigid ground in Gazebo (no sinkage, no flowing sand)",
         "State it in every paper. Limit sim claims to geometric traps. Test granular "
         "cases on the real robot or in a terramechanics simulator."],
        ["Parameters are datasheet values, not measurements",
         "Bench a single corner module, a drawbar test and a tilt board early (A5, A6, A7). "
         "Report uncalibrated vs calibrated results separately."],
        ["Slow simulation (real-time factor 0.4–0.65)",
         "Speed does not change correctness, but it limits data volume and sensor timing. "
         "Do RL in a reduced model in a GPU simulator, then check it in Gazebo."],
        ["Coarse terrain (8-bit heightmap, 73 mm cells, 19.6 mm steps)",
         "Wheels appear 7–15 mm inside the rock. Contact tests with other detectors and "
         "wheel shapes are queued; use finer heightmaps for contact-sensitive work."],
        ["Run-to-run variation on rock (31–98 % tracking)",
         "Fixed starts, a reset per trial, several repetitions, and medians with spread."],
    ], [0.36, 0.64])

    d.h2("6. Suggested order of papers")
    d.bullets([
        "**First: RQ5, the engineering paper.** Most parts already work in simulation.",
        "**Second: RQ2, traction-vector extraction.** It is the most novel. It needs the Stage D "
        "controller, the stuck detector and real C5/C8 runs. Target IROS 2027 or RA-L with the "
        "IROS option (deadline 1 March 2027); early sim results fit an IROS/ICRA space- or "
        "field-robotics workshop.",
        "**Third: RQ1, adaptive width and height.** It needs the CoG table, the tilt-table "
        "results (A7) and the elevation map (B4).",
        "**Alongside: RQ4, the fidelity benchmark.** Collect sim-vs-real data from every "
        "real-robot test. It costs little extra.",
        "**Last: RQ3, anticipatory vs end-to-end.** It needs vision and RL, and other groups "
        "(ETH, JPL, CTU) may get there first. A reduced, model-based-only version can be folded "
        "into the RQ1 paper.",
    ])

    d.h2("7. Venues")
    d.table(["Venue", "Fits", "Note"], [
        ["IROS 2027 / RA-L (IROS option)", "RQ2, RQ1", "Deadline 1 March 2027. ICRA 2027 closed on 15 Sep 2026."],
        ["Journal of Field Robotics", "RQ1 + RQ2 with field data", "Needs real-robot results."],
        ["J. Terramechanics", "Only with real soil tests", "Not for rigid-ground sim work."],
        ["JOSS, ROSCon talk", "RQ5", "Software paper; quickest."],
        ["iSpaRo, ASTRA, IEEE Aerospace", "RQ2, RQ4", "Space-robotics outlets."],
        ["ICRA/IROS workshops", "Early RQ1/RQ2", "Usually non-archival, so the full paper can follow."],
    ], [0.34, 0.28, 0.38])

    d.h2("8. What is needed from you")
    d.bullets([
        "The exact JGB37 variant (voltage, gear ratio, rated rpm). It sets top speed and torque.",
        "One corner module on a bench with a current sensor and an encoder: torque–speed "
        "curve, step response, steering speed under load, lift creep test.",
        "A drawbar pull test and a tilt board on your real surfaces (μ, slip vs pull, tip angle).",
        "A 2–3 hour still IMU recording for Allan variance; still lidar, depth and ToF captures.",
        "Run: sudo apt install ros-lyrical-pointcloud-to-laserscan (needed for /scan).",
    ])

    d.h2("9. Key references")
    d.p("All checked against arXiv abstract pages or Crossref DOI metadata on 10 Dec 2026. "
        "Full table with links: LIT_CHECK.md.", size=8.5, color=MUTED)
    refs = [
        "Iagnemma, Rzepniewski, Dubowsky, Schenker. Control of robotic vehicles with actively "
        "articulated suspensions in rough terrain. Autonomous Robots 14(1), 2003.",
        "Papadopoulos, Rey. A new measure of tipover stability margin for mobile manipulators. ICRA 1996.",
        "Grand, Ben Amar, Plumet, Bidaud. Stability and traction optimization of a "
        "reconfigurable wheel-legged robot. IJRR 23, 2004.",
        "Cordes, Kirchner, Babu. Design and field testing of a rover with an actively "
        "articulated suspension system in a Mars analog terrain. J. Field Robotics 35, 2018.",
        "Creager et al. Push–pull locomotion for vehicle extrication. J. Terramechanics 57, 2015.",
        "Moreland, Skonieczny, Asnani, Creager, Oravec, Wettergreen. Inching locomotion for "
        "planetary rover mobility. IEEE Aerospace 2011.",
        "Shrivastava et al. Material remodeling and unconventional gaits facilitate locomotion "
        "of a robophysical rover over granular terrain. Science Robotics 5(42), 2020.",
        "Kleinow et al. Autonomous stabilization of a variable-geometry robotic platform. SPIE "
        "Defense + Commercial Sensing 2022, presentation only (PC12124), doi:10.1117/12.2620768.",
        "Bouton et al. Learning all-terrain locomotion for a planetary rover with actively "
        "articulated suspension. arXiv 2606.06790, 2026 (JPL ERNEST).",
        "Lee, Bjelonic, Reske, Wellhausen, Miki, Hutter. Learning robust autonomous navigation "
        "and locomotion for wheeled-legged robots. Science Robotics 9(89), 2024.",
        "Xu, Pan, Xiao. Reinforcement learning for wheeled mobility on vertically challenging "
        "terrain. arXiv 2409.02383.",
        "Frey et al. Fast traversability estimation for Wild Visual Navigation. RSS 2023.",
        "Miki et al. Elevation mapping for locomotion and navigation using GPU. IROS 2022.",
        "Macenski et al. Cost-aware kinematically feasible planning for mobile and surface "
        "robotics. IEEE Robotics and Automation Practice, 2026, doi:10.1109/RAP.2026.3684018.",
        "Ishigami et al. Terramechanics-based model for steering maneuver of planetary "
        "exploration rovers on loose soil. J. Field Robotics 24(3), 2007.",
        "Zhang, Dai, Hu, Negrut. High-fidelity discrete element simulation to calibrate an "
        "expeditious terramechanics model. arXiv 2407.18903.",
        "Kern et al. Data-driven terramechanics approach towards a realistic real-time "
        "simulator for lunar rovers. iSpaRo 2025, pp. 662–668 (arXiv 2601.04547).",
        "Bjelonic, Tischhauser, Hutter. Towards bridging the gap: systematic sim-to-real "
        "transfer for diverse legged robots. IJRR 2026, doi:10.1177/02783649261459628.",
        "Hwangbo et al. Learning agile and dynamic motor skills for legged robots. "
        "Science Robotics 2019.",
        "Kadian et al. Sim2Real predictivity. RA-L 2020.",
        "Meirion-Griffith, Spenko. Small-wheel pressure–sinkage model. J. Terramechanics 2011.",
        "Rudin et al. Learning to walk in minutes using massively parallel deep RL. CoRL 2021, "
        "PMLR 164:91–100.",
        "Wong. Theory of Ground Vehicles, 4th ed., 2008.",
        "Reid, Fitch, Göktoğan, Sukkarieh. Sampling-based hierarchical motion planning for a "
        "reconfigurable wheel-on-leg planetary analogue exploration rover. JFR 37(5), 2020.",
        "Wang et al. A contact-maintaining track width regulation framework for wheel-legged "
        "robots. IEEE/ASME T-Mech 31(3), 2026.",
        "Zhao, Xie, Wang, Meng. ODD: Omni differential drive for simultaneous reconfiguration "
        "and omnidirectional mobility of wheeled robots. RA-L 10(6), 2025.",
        "Bouton, Gao. MARCEL: Mobile active rover chassis for enhanced locomotion. JFR 40(6), 2023.",
        "Promit, Chakma, Sourov, Rahman. Escape without a recipe: maneuver-agnostic Mars rover "
        "recovery from granular entrapment. arXiv 2610.24827, IROS 2026 Space Robotics Workshop.",
        "Francis et al. Design and test of the VIPER mobility actuators. 48th Aerospace "
        "Mechanisms Symposium, NTRS 20250000568.",
        "Miki, Lee, Hwangbo, Wellhausen, Koltun, Hutter. Learning robust perceptive locomotion "
        "for quadrupedal robots in the wild. Science Robotics 7(62), 2022.",
        "Číhala, Pecka, Svoboda, Zimmermann. Manual, semi or fully autonomous flipper control? "
        "A framework for fair comparison. arXiv 2503.14389, 2025.",
        "Číhala, Sarga, Pecka, Svoboda, Zimmermann. arXiv 2610.13838, 2026 (mapless anti-stuck "
        "flipper controller for tracked robots; title not quoted, see LIT_CHECK.md).",
    ]
    for i, r in enumerate(refs, 1):
        d.p(f"[{i}] {r}", size=8.2, indent=0, after=2.5)
    d.close()


# ============================================================ status report
def status_report(path):
    d = Doc(path, "Masqiller simulation status report", DATE)
    d.title_block(
        "Masqiller simulation: status report",
        "Where the simulation stands, what it can already show, and what it still needs",
        f"{DATE} · ROS 2 Lyrical, Gazebo Sim 10 (DART) · worlds: flat test, "
        "RoboTerrain Rubicon, Yosemite 1:1 · source: masqiller_tests/REPORT.md")

    d.callout("Summary",
        "The model matches the CAD, every degree of freedom moves, and the numerics are "
        "healthy (gates A1–A3 pass). The ride-height lifts, which never moved before, now "
        "raise the chassis 80 mm in 6.7 s, and the corner leveller holds the body at 1.2° "
        "on an 11° slope. The simulation is still too slow (A4: real-time factor 0.41–0.65). "
        "Motor, grip and sensor-noise models (A5, A6, A8) are being built from datasheet "
        "values and need your bench measurements to become calibrated. Wheels visibly sink "
        "7–15 mm into the Rubicon rock; contact tests are re-queued after a script fix.")

    d.h2("1. Realism gates")
    d.table(["Gate", "Status", "Detail"], [
        ["A1 Model = CAD", "**Pass**", "Joints within 2 mm, 14.957 kg. CoG-vs-configuration "
         "table being built."],
        ["A2 Every DoF works", "**Pass (sim)**", "All 18 follower joints, width while driving "
         "(drift 14 cm → 0.2 cm after the driver fix), lifts 0 → 80 mm. Real belt friction "
         "still to check."],
        ["A3 Numerically healthy", "**Pass**", "Rest jitter 0–0.4 mm, creep ≤ 1.3 mm; halving "
         "the step changes moves 1–3 % (spin 5.6 %)."],
        ["A4 Performance", "**Fail**", "Real-time factor 0.41–0.65 (target ≥ 0.9 flat). "
         "Clean benchmark of 7 configurations queued for a quiet machine."],
        ["A5 Real motors", "In progress", "Torque–speed, current limit and battery model "
         "from datasheets. Needs the JGB37 variant."],
        ["A6 Contact and terrain", "In progress", "Per-surface grip presets (uncalibrated). "
         "Wheel penetration on Rubicon being tested."],
        ["A7 Stability envelope", "In progress", "Tilt test and CoG table running. "
         "Leveller works (section 3)."],
        ["A8 Sensor realism", "In progress", "Datasheet noise for IMU, lidar, D435i and ToF; "
         "Allan variance from your recording later."],
        ["A10 Validation courses", "**Done**", "C0–C9 plus C9R specified and built as a "
         "world; added to the install, rebuild pending."],
    ], [0.24, 0.16, 0.60])

    d.h2("2. Driving in each world")
    d.p("Tracking is the share of the commanded speed the robot reached (moves at 0.3 m/s).")
    d.table(["World", "Forward", "Crab", "Diagonal", "Spin", "Wheel slip", "Max tilt"], [
        ["Flat, 1 ms step", "99 %", "99 %", "101 %", "97 %", "≤ 2 %", "0.1°"],
        ["Rubicon (rock)", "99 %", "100 %", "98 %", "98 %", "≤ 4 %", "14° (was 34°)"],
        ["Yosemite meadow, soil on", "16–24 %", "18–42 %", "31–36 %", "24 %", "50–75 %", "3°"],
    ], [0.27, 0.11, 0.11, 0.12, 0.10, 0.14, 0.15])
    d.p("Rubicon diagonal and spin vary between runs (31–98 %) because of where earlier "
        "moves leave the robot on the rock; fixed-start trials are needed. The Yosemite "
        "soil model was built for 150 mm wheels and is unproven for 80 mm wheels until a "
        "real grass pull test.", size=8.8, color=MUTED)

    d.h2("3. Ride height and auto-levelling")
    d.h3("The lift fix")
    d.p("The lifts never moved because of the order in which DART applies joint "
        "constraints: position limit, then velocity limit, then the servo. Under the body's "
        "weight the carriage latched onto its velocity limit, slid to the lower stop and "
        "stayed there. The fix gives the joint a 10 mm travel margin, a velocity limit it "
        "never reaches, and 150 N of friction to model the self-locking screw. A small node "
        "(lift_actuator.py) applies the real 12 mm/s screw speed to the commands.")
    d.bullets([
        "Flat world: all four corners 0 → 80.0 mm in 6.7 s; body rose 80 mm and stayed level; "
        "springs unchanged (±0.2 mm), so the lifts carry the load.",
        "Yosemite demo: nose up −15.4°, nose down +13.9°, roll +6.7° and −7.5° from the "
        "corner lifts alone.",
        "Rubicon demo, 11.9° slope: lifting the front levelled the body to −2.2° pitch.",
    ])
    d.h3("Auto-levelling on an 11° Rubicon slope")

    def lev(fig, rect):
        l, b, w, h = rect
        modes = ["Off", "Load balance", "Balance + level"]
        a1 = fig.add_axes([l + w * 0.06, b + h * 0.13, w * 0.40, h * 0.72])
        x = range(3)
        rest, after = [32.4, 10.9, 9.7], [21.0, 14.0, 5.4]
        bw = 0.36
        a1.bar([i - bw / 2 - 0.01 for i in x], rest, bw, color=C1, label="At rest")
        a1.bar([i + bw / 2 + 0.01 for i in x], after, bw, color=C2,
               label="10 s after a drive")
        for i in x:
            a1.text(i - bw / 2 - 0.01, rest[i] + 0.8, f"{rest[i]:g}", ha="center",
                    fontsize=7, color=INK, family=FAMILY)
            a1.text(i + bw / 2 + 0.01, after[i] + 0.8, f"{after[i]:g}", ha="center",
                    fontsize=7, color=INK, family=FAMILY)
        a1.set_xticks(list(x))
        a1.set_xticklabels(modes, family=FAMILY)
        a1.set_ylim(0, 38)
        style_ax(a1)
        a1.set_title("Spring spread across the 4 corners (mm)", fontsize=8.2,
                     color=INK, loc="left", family=FAMILY)
        a1.legend(fontsize=7, frameon=False, loc="upper right", labelcolor=INK)
        a2 = fig.add_axes([l + w * 0.58, b + h * 0.13, w * 0.40, h * 0.72])
        pitch = [11.2, 11.6, 1.2]
        a2.bar(list(x), pitch, 0.5, color=C1)
        for i in x:
            a2.text(i, pitch[i] + 0.3, f"{pitch[i]:g}°", ha="center", fontsize=7,
                    color=INK, family=FAMILY)
        a2.set_xticks(list(x))
        a2.set_xticklabels(modes, family=FAMILY)
        a2.set_ylim(0, 14)
        style_ax(a2)
        a2.set_title("Body pitch at rest (°)", fontsize=8.2, color=INK, loc="left",
                     family=FAMILY)
    d.figure(175, lev, "Figure 1. Corner leveller on Rubicon (lev3 runs). Balancing loads "
             "alone evens the springs but leaves the body tilted; balancing plus levelling "
             "does both. The leveller holds still while driving by design, so the spread "
             "rises during a drive and recovers about 10 s after stopping. 10 s after a "
             "drive with the full leveller: roll −0.5°, pitch 0.2°.")

    d.h2("4. Simulation speed (A4)")

    def rtf(fig, rect):
        l, b, w, h = rect
        ax = fig.add_axes([l + w * 0.13, b + h * 0.2, w * 0.6, h * 0.6])
        cases = ["All sensors", "No sensors"]
        vals = [0.41, 0.55]
        ax.barh(cases, vals, 0.5, color=C1)
        for i, v in enumerate(vals):
            ax.text(v + 0.01, i, f"{v:.2f}", va="center", fontsize=7.5, color=INK,
                    family=FAMILY)
        ax.axvline(0.9, color=MUTED, lw=0.9, ls=(0, (3, 2)))
        ax.text(0.905, -0.45, "target 0.9", ha="left", fontsize=7, color=MUTED,
                family=FAMILY)
        ax.set_xlim(0, 1.0)
        ax.invert_yaxis()
        style_ax(ax)
        ax.yaxis.grid(False)
        ax.xaxis.grid(True, color="#eaeef2", lw=0.6)
        ax.set_title("Real-time factor, flat world (rough: busy machine)", fontsize=8.2,
                     color=INK, loc="left", family=FAMILY)
        for t in ax.get_yticklabels():
            t.set_family(FAMILY)
    d.figure(120, rtf, "Figure 2. The sensors cost about a quarter of the speed; physics alone "
             "(50-link model, 18 follower joints, 1 ms step) caps it near 0.55 on this laptop. "
             "The queued benchmark tests cascade on/stages/off, no ToF and a 2 ms step.")

    d.h2("5. Wheels sinking into the Rubicon rock")
    d.table(["Wheel", "Front left", "Front right", "Rear left", "Rear right"],
            [["Penetration at rest", "7.0 mm", "15.1 mm", "0", "0.8 mm"]],
            [0.28, 0.18, 0.18, 0.18, 0.18])
    d.bullets([
        "Rubicon's heightmap is an 8-bit image (513 × 513 over 37.5 m): 73 mm cells and "
        "19.6 mm height steps under an 80 mm wheel.",
        "The GUI draws the rock with level-of-detail and a normal map, so what you see is "
        "not exactly the physics surface.",
        "Test: cylinder wheels with the ODE and Bullet collision detectors, and sphere "
        "wheels. The first attempt crashed on a script bug (an integer in a velocity "
        "message), now fixed; the runs are re-queued and wait for free memory.",
    ])

    d.h2("6. Workflow phases (ROS_WORKFLOW.md)")
    d.table(["Phase", "Status"], [
        ["1–2 Model, teleop, swerve driver and odometry", "**Done** in simulation"],
        ["3–5 IMU + EKF, lidar, mapping", "In progress in simulation (nav agent). /scan "
         "needs the pointcloud_to_laserscan package"],
        ["6 Navigation (Nav2, omni motion, footprint following the width)", "In progress in simulation"],
        ["7 Hardware interface and bring-up", "Being prepared: hardware plugin, bring-up "
         "launch, and a mount audit of the lidar, IMU and D435i against the CAD"],
        ["8–9 Real-robot tests", "Need the robot; logging tools being prepared"],
    ], [0.52, 0.48])

    d.h2("7. Open issues")
    d.table(["Issue", "Proposed next step"], [
        ["Springs bottom out with +6 kg or on twisted ground (9.5 mm bump travel)",
         "Back the coilover collar off 8 mm (tested in sim: +6 kg then rests at +1 mm, "
         "no stop hits); keep the leveller for uneven ground."],
        ["Tip-over in the Rubicon DoF demo while driving and changing width on a 12° slope",
         "Analyse steps 27–28. Limit width changes while moving on slopes, using the live "
         "stability margin (Stage D)."],
        ["Leveller only works when stopped", "Level at low driving speed next; predictive "
         "levelling from the terrain ahead later."],
        ["Top speed 0.6 m/s and motor torque unknown", "Needs the JGB37 variant and a bench test."],
        ["PID gains not tuned", "Deferred until the motor model and bench data exist."],
    ], [0.45, 0.55])
    d.close()


if __name__ == "__main__":
    research_plan(os.path.join(OUT, "Masqiller_Research_Plan.pdf"))
    status_report(os.path.join(OUT, "Masqiller_Sim_Status_Report.pdf"))
    print("ok")
