"""Build the two research PDFs. Run: python3 make_pdfs.py  (matplotlib only)."""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pdfkit_mpl import Doc, INK, MUTED, RULE, ACCENT, FAMILY, CW
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT = os.path.dirname(os.path.abspath(__file__))
DATE = "11 December 2026"
RQ1_PNG = os.path.join(OUT, "rq1_analysis", "rq1_envelope.png")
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
    d = Doc(path, "Masqiller research plan", f"Draft 3 · {DATE}")
    d.title_block(
        "Masqiller: research plan",
        "Terrain-adaptive track width, ride height and stuck-wheel recovery "
        "on a reconfigurable four-wheel swerve rover",
        f"Draft 3 · {DATE} · Built from ROADMAP.md, the simulation test report "
        "(masqiller_tests/REPORT.md), the A10 validation courses and the first RQ1 analysis. "
        "All references checked against arXiv or Crossref on 10 Dec 2026 (see LIT_CHECK.md).")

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
        ["Wheel drive", "4", "JGB37-520 12 V 330 rpm (1:18.8), datasheet stall 0.11 N·m at the wheel; "
         "too weak for slopes in the sim, so the 107 rpm (1:56) version is recommended"],
        ["Steering", "4", "NEMA17 stepper, ±90°, slewed at 2.7 rad/s"],
        ["Corner lift (ride height)", "4", "Self-locking T8×2 lead screw, 0–80 mm at 12 mm/s"],
        ["Track width", "1 (sim: 2)", "Belt cascade, +108 / −120 mm per side, 0.05 m/s"],
        ["Suspension springs (passive)", "4", "9.5 mm bump, 25 mm droop at the unloaded ride height"],
        ["Coupled, no own actuator", "19", "10 cascade stages, 8 four-bar arms, right arm = left arm"],
    ], [0.32, 0.12, 0.56])
    d.p("**Sensors (since 11 Dec 2026):** RPLIDAR A1M8 2D lidar (replaces the Unitree L2), "
        "Intel RealSense D435i at the front plus a rear camera, three BMI088 IMUs cross-checked by "
        "a fusion node, and eight VL53L1X time-of-flight sensors that look at the ground around the "
        "chassis. **Compute:** Jetson Orin Nano Super 8 GB + Teensy 4.1. **Power:** 3S LiPo, "
        "L298N drivers. **Mass:** 14.96 kg (CAD). **Wheels:** 80 mm diameter.")

    d.need(200)
    d.h2("2. Research questions")

    def rq(title, rows, fig=None):
        d.h3(title)
        if fig:
            d.figure(*fig)
        d.table(["Item", "Plan"], rows, [0.19, 0.81])

    def rq1_fig(fig, rect):
        ax = fig.add_axes(rect)
        ax.imshow(plt.imread(RQ1_PNG), interpolation="lanczos")
        ax.set_aspect("equal")
        ax.axis("off")
    rq1_figure = (CW * 645 / 1080, rq1_fig,
                  "Figure 1. RQ1 side-slope envelope (rq1_analysis/rq1_envelope.png). "
                  "Coloured: tip limit minus a 10° reserve, by lift. Grey dashed: slide limit "
                  "atan(μ) for the A6 literature surfaces. The safe slope is the lower of the two, "
                  "so beyond the crossover track widening gains nothing. Static analysis; μ not yet "
                  "measured.")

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
        ["Evidence so far", "**First RQ1 analysis (11 Dec, static, literature μ, 10° reserve; "
         "Figure 1).** Narrow is tip-limited at **14–19°** safe side slope (18.7 / 16.3 / 14.2° at "
         "lift 0 / 40 / 80 mm). Past a μ-dependent track (436 mm asphalt, 348 mm packed dirt, "
         "262 mm grass) the robot **slides before it tips**, so the wide setting (692 mm) never "
         "raises the side-slope limit on any modelled surface. Widening narrow → mid costs about "
         "**10 J** (about 0.36 m of driving), so the real cost of being wide is footprint, not "
         "energy. So the controller needs a **μ estimate**, not just the slope. Also: the A7 sim "
         "tilt test matches the tip model within 0.6° (18/18), and the corner leveller holds the "
         "body at 1.2° pitch on an 11° Rubicon slope (11.2° with it off)."],
        ["Refined question", "How narrow can the robot safely be for this surface? The useful "
         "range is narrow → the grip crossover track, which depends on μ. Rule to test: track ≥ "
         "max(passage minimum, crossover(μ, lift)), and keep the lift low while tip-limited. The "
         "hypothesis above should be re-worded: widening raises the side-slope limit only up to "
         "the slide limit atan(μ)."],
        ["Closest work", "Iagnemma et al. 2003; Grand et al. 2004; Cordes et al. 2018 (SherpaTT); "
         "Reid et al. 2020 (MAMMOTH: footprint and height planning with an energy cost); "
         "Wang et al. 2026 (online track-width control on a wheel-legged robot); Zhao et al. 2025 "
         "(ODD, spacing changed while driving); Kleinow et al. 2022 (a talk, not a paper)."],
        ["Novelty", "**Moderate.** Reconfiguring for stability is old, so frame it as \"when is "
         "reconfiguring worth it?\": a swerve base with continuous width and per-corner height, "
         "driven by the map, with a dynamic Nav2 footprint and a measured cost/benefit."],
    ], rq1_figure)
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
        ["Status", "Pilot started 11 Dec: reverse, push-pull, lift-only and lift + steer the "
         "other three wheels, in the C8 pit and C5 ditch, with ideal and real motors. No results "
         "yet; the motor cases are being re-run after the motor-model fix. The weak 330 rpm drive "
         "motor (holds about 4–8.5° in the sim) limits every escape that relies on wheel torque."],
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
         "50–75 % slip for 80 mm wheels; the ODE contact checker let wheels sink up to 39 mm into "
         "heightmaps (Bullet: 4 mm); a DART limit/servo ordering issue that froze the lifts; "
         "Gazebo's perfect IMU orientation; a motor-model scale factor that doubled static wheel "
         "loads. All found and fixed in the sim, each a measurable source of sim-to-real error."],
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
    d.figure(150, stages, "Figure 2. Stages of the roadmap and where each research "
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
        ["Slow simulation (real-time factor 0.35–0.69 while driving)",
         "Speed does not change correctness, but it limits data volume and sensor timing. "
         "Do RL in a reduced model in a GPU simulator, then check it in Gazebo."],
        ["Coarse terrain (8-bit heightmap, 73 mm cells, 19.6 mm steps)",
         "Wheels sank up to 39 mm with the ODE contact checker; Bullet keeps it to 4.2 mm and "
         "is now the default on RoboTerrain. Yosemite still to check. Use finer heightmaps for "
         "contact-sensitive work."],
        ["Model bugs that look like physics",
         "The motor model's \"cannot climb 5°\" was a scale-factor bug. Before trusting a "
         "surprising result, check it against a hand calculation and a diagnostic run."],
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
        "**Third: RQ1, adaptive width and height.** The CoG table, the tilt test (A7) and a "
        "first static analysis are done; it still needs the elevation map (B4), a μ estimate "
        "and the C2 side-slope runs.",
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
        "A bench test of one drive motor (stall torque and current, a5/fit_motor.py). It decides "
        "between the 107 rpm (1:56) motor and running the 330 rpm motor on 24 V.",
        "The LiPo capacity (2.2 Ah is assumed) and how the three BMI088s connect (SPI or I2C, to "
        "which board).",
        "One corner module on a bench with a current sensor and an encoder: torque–speed "
        "curve, step response, steering speed under load, lift creep test.",
        "A drawbar pull test and a tilt board on your real surfaces (μ, slip vs pull, tip angle).",
        "A 2–3 hour still IMU recording for Allan variance; still lidar, depth and ToF captures.",
        "Measurements M1–M13 of the real robot (SENSOR_MOUNTS.md §7), the JGB37 encoder counts "
        "and the width-belt scale.",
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
        d.need(2 * 8.2 * 1.42 + 3)
        d.p(f"[{i}] {r}", size=8.2, indent=0, after=2.5)
    d.close()


# ============================================================ status report
def status_report(path):
    d = Doc(path, "Masqiller simulation status report", f"Draft 2 · {DATE}")
    d.title_block(
        "Masqiller simulation: status report",
        "Where the simulation stands, what it can already show, and what it still needs",
        f"Draft 2 · {DATE} · ROS 2 Lyrical, Gazebo Sim 10 (DART; Bullet contact on RoboTerrain) · "
        "worlds: flat test, A10 validation courses, RoboTerrain Rubicon, Yosemite 1:1 · "
        "source: masqiller_tests/REPORT.md §13 and PROGRESS_LOG.md")

    d.callout("Summary",
        "Gates A1–A3 pass, and the A7 tilt test now passes too (sim within 0.6° of the tip model "
        "in 18/18 cases). The motor, grip and sensor-noise models (A5, A6, A8) exist but are "
        "uncalibrated. **The biggest finding is the drive motor:** after a bug in the motor model "
        "was fixed, the real 330 rpm JGB37-520 holds only about 4° (datasheet torque) to 8.5° "
        "(realistic gearbox) in the sim, matching the hand calculation; the 107 rpm (1:56) version "
        "is recommended, pending a bench test. Wheel sinking on Rubicon is fixed (Bullet contact, "
        "39 → 4 mm), the stability guard stops the flip that happened in the DoF demo, and the "
        "nav stack runs through Nav2 (6/10 goals; the EKF passes, but only without sensor noise). "
        "The simulation is still too slow (A4 fail).")

    d.h2("1. Realism gates (Stage A)")
    d.table(["Gate", "Status", "Detail"], [
        ["A1 Model = CAD", "**Pass**", "Joints within 2 mm, 14.957 kg. CoG 174.9 / 191.7 / "
         "208.5 mm above ground at lift 0 / 40 / 80 mm; width does not move it."],
        ["A2 Every DoF works", "**Pass (sim)**", "All 18 follower joints, width while driving "
         "(drift 14 cm → 0.2 cm after the driver fix), lifts 0 → 80 mm in 6.7 s. Real belt "
         "friction still to check."],
        ["A3 Numerically healthy", "**Pass**", "Rest jitter 0–0.4 mm, creep ≤ 1.3 mm; halving "
         "the step changes moves 1–3 % (spin 5.6 %)."],
        ["A4 Performance", "**Fail**", "Driving RTF 0.43–0.63 on the flat world, 0.35–0.37 on "
         "Rubicon (target ≥ 0.9 flat, ≥ 0.7 Rubicon); see section 6. Yosemite crop in progress."],
        ["A5 Real motors", "**Partial**", "Model done (torque–speed, current limit, heating, 3S "
         "LiPo, L298N drop). A scale bug was found and fixed; the real motor is too weak for "
         "slopes (section 3). Calibration needs a bench test."],
        ["A6 Contact and terrain", "**Partial**", "9 surface presets (literature μ, uncalibrated); "
         "slides at tan(slope) ≈ μ as modelled. Sinking fixed with Bullet on RoboTerrain; "
         "Yosemite still to check. Needs real drawbar tests."],
        ["A7 Stability envelope", "**Pass (sim)**", "Tilt test within 0.6° of the model, 18/18. "
         "Safe side slope narrow 18 / 16 / 13°, mid/wide about 30°; fore/aft 24 / 22 / 20° "
         "(lift 0 / 40 / 80 mm). Real tilt board not started."],
        ["A8 Sensor realism", "**Partial**", "Datasheet noise in the sim (within 1–3 %); attitude "
         "filter; triple-IMU fusion self-test passes. Real Allan variance and captures later."],
        ["A9 Environment", "**Partial**", "Wind re-test valid: no effect up to 83 N. Battery sag "
         "in the motor model. Temperature not modelled."],
        ["A10 Validation courses", "**Done**", "C0–C9 plus C9R specified and built as a world."],
    ], [0.24, 0.14, 0.62])

    d.h2("2. State estimation, navigation, recovery (Stages B–D)")
    d.table(["Gate", "Status", "Detail"], [
        ["B1 IMU + EKF", "**Pass (noise-free)**", "Spin yaw error 10.3° → 0.15°; drive-and-turn "
         "7.3 → 0.5 cm. Re-test with sensor noise and the IMU fusion pending."],
        ["B2 LiDAR /scan", "**Pass (old L2)**", "Posts within 0.2–0.9 cm. Now /scan comes "
         "straight from the RPLIDAR A1M8; not yet re-run with it."],
        ["B3 Localisation for terrain", "**Partial**", "2D SLAM passes in a walled world (≤ 6.3 cm), "
         "fails in a featureless one (0.11 m). Visual-inertial odometry (D435i + IMUs) not started."],
        ["B4 Elevation map", "In progress", "From D435i depth (the 2D lidar cannot see the ground)."],
        ["B5 Slip / stuck signals", "In progress", "Gate: flag a stuck wheel in < 0.5 s."],
        ["C1 Nav2 (MPPI Omni)", "**Partial**", "6/10 goals; a 60 mm kerb is seen too late "
         "(section 5)."],
        ["C2 Traversability layer", "In progress", "Slope, step, roughness, with the A7 and A5 limits."],
        ["C3 Dynamic footprint", "In progress", "Footprint follows the measured width."],
        ["C4 Cliff layer", "**Partial**", "Stays on a 250 mm platform at 0.3 m/s with no margin; "
         "went over at 0.45 m/s. Speed capped at 0.3 m/s."],
        ["C5 Rubicon / Yosemite gate", "Not started", "After C1–C3 pass on the flat world."],
        ["D1 Stability monitor", "**Done**", "Stability guard: the flipping replay now stops "
         "upright at 31°; normal driving unchanged (96–99 %). Off by default for now."],
        ["D3/D4 Stuck detection, RQ2 escape", "In progress", "Stuck detector and RQ2 pilot started."],
    ], [0.24, 0.17, 0.59])

    d.h2("3. Drive motor: a model bug, then a real gearing problem")
    d.p("The motor-model robot could not climb even 5°. A diagnostic run on the 5° board showed "
        "the true load per wheel is 0.128 N·m (m·g·r·sin 5° / 4), but the model used 0.255 N·m: "
        "a factor of 2 meant only for the acceleration part (effort_scale) was applied to every "
        "load. Fixed: effort unscaled, 0.5 on the acceleration term only. With the fix the "
        "diagnostic run climbed the whole board, and **every motor slope result from before the "
        "fix is void**.")
    d.p("After the fix, the real drive motor (JGB37-520 12 V 330 rpm, 1:18.8) behaves as the hand "
        "formula asin(4·τ_stall / (m·g·r)) predicts:")
    d.table(["Motor (stall torque at the wheel)", "Hold (calc.)", "5°", "10°", "15°", "20°", "25°"], [
        ["Ideal servo (no torque limit)", "—", "climbed", "climbed", "climbed", "stall*", "climbed"],
        ["330 rpm, datasheet (0.108 N·m)", "4.2°", "stall", "stall", "stall", "stall", "stall"],
        ["330 rpm, gearbox η 0.6 (0.218 N·m)", "8.5°", "**climbed**", "stall", "stall", "stall", "stall"],
        ["330 rpm datasheet, 3S LiPo + L298N", "—", "stall", "stall", "stall", "stall", "stall"],
        ["330 rpm η 0.6, 3S LiPo + L298N", "—", "**climbed**", "stall", "stall", "stall", "stall"],
        ["107 rpm (0.29 N·m), LiPo + L298N", "11.6° at 12 V", "stall", "stall", "in progress",
         "in progress", "in progress"],
        ["107 rpm encoder (0.47 N·m), LiPo + L298N", "18.7° at 12 V", "queued", "queued", "queued",
         "queued", "queued"],
    ], [0.34, 0.13, 0.11, 0.105, 0.105, 0.105, 0.105], size=7.8)
    d.need(40)
    d.p("C1 slope ladder, 0.75 m of climb per board at 0.3 m/s. \"Stall\" = stopped before the top. "
        "*The ideal 20° run climbed the first time; on the re-run a wheel caught the board edge. "
        "Parked robots never rolled back (the model gearbox does not back-drive).",
        size=8.3, color=MUTED)

    def ladder(fig, rect):
        l, b, w, h = rect
        ax = fig.add_axes([l + w * 0.08, b + h * 0.16, w * 0.62, h * 0.70])
        boards = [5, 10, 15, 20, 25]
        vend = [0.401, 0.185, 0.046, 0.0, 0.0]
        eta = [0.749, 0.31, 0.249, 0.174, 0.027]
        bw = 0.36
        x = list(range(5))
        ax.bar([i - bw / 2 - 0.02 for i in x], vend, bw, color=C1,
               label="330 rpm, datasheet torque (0.108 N·m)")
        ax.bar([i + bw / 2 + 0.02 for i in x], eta, bw, color=C2,
               label="330 rpm, gearbox η 0.6 (0.218 N·m)")
        for i in x:
            ax.text(i - bw / 2 - 0.02, vend[i] + 0.015, f"{vend[i]:.2f}", ha="center",
                    fontsize=6.8, color=INK, family=FAMILY)
            ax.text(i + bw / 2 + 0.02, eta[i] + 0.015, f"{eta[i]:.2f}", ha="center",
                    fontsize=6.8, color=INK, family=FAMILY)
        ax.axhline(0.75, color=MUTED, lw=0.9, ls=(0, (3, 2)))
        ax.text(4.45, 0.765, "top of board", ha="right", fontsize=7, color=MUTED, family=FAMILY)
        ax.set_xticks(x)
        ax.set_xticklabels([f"{v}°" for v in boards], family=FAMILY)
        ax.set_ylim(0, 0.86)
        style_ax(ax)
        ax.set_title("Distance climbed on each board (m), 12 V supply, after the fix",
                     fontsize=8.2, color=INK, loc="left", family=FAMILY)
        ax.legend(fontsize=7, frameon=False, loc="upper left", bbox_to_anchor=(1.02, 1.0),
                  labelcolor=INK)
    d.figure(150, ladder, "Figure 1. Slope ladder with the robot's real drive motor "
             "(results_slope330b.log). The datasheet-torque motor stalls on every board; the "
             "realistic-gearbox version climbs only the 5° board.")
    d.callout("Finding and recommendation",
        "The 330 rpm gearing trades torque for speed the robot never uses: Nav2 is capped at "
        "0.3 m/s (7.5 rad/s at the wheel), while this motor spins at 34.6 rad/s with no load. "
        "**Recommended:** the JGB37-520 1:56 (107 rpm), 0.29–0.47 N·m and 11–19° hold at 12 V, "
        "0.45 m/s top speed; or the 330 rpm motor on 24 V if the driver allows. A bench test of "
        "one motor decides. **Caution:** the first two 107 rpm boards on the LiPo + L298N chain "
        "stalled (0.55 m and 0.25 m); the 11–19° figure assumes 12 V at the motor and no driver "
        "drop, so wait for the full run. The **L298N** drops about 2.5 V at 1 A (1.9 V + "
        "0.65 Ω·I) and has no current sensing; a MOSFET driver with current sensing (VNH5019 "
        "class) is recommended instead.")

    d.h2("4. Other new results")
    d.h3("Wheel sinking on Rubicon: fixed")
    d.table(["Setup (same Rubicon drive)", "Worst penetration", "Mean"], [
        ["Cylinder wheels, ODE contact checker (old)", "39.2 mm", "14.8 mm"],
        ["Sphere wheels, ODE", "39.6 mm", "10.1 mm"],
        ["**Cylinder wheels, Bullet contact checker (now default)**", "**4.2 mm**", "**0.6 mm**"],
    ], [0.56, 0.24, 0.20])
    d.p("The ODE contact checker missed heightmap contacts; the wheel shape did not matter. The "
        "4 RoboTerrain worlds now use Bullet. Driving on Bullet: forward 96 %, reverse 99 %, "
        "crab 100 %, diagonal 98 %, spin 99 %, wheel slip ≤ 3.6 %, max tilt 9.5° (ODE: 14°). "
        "Yosemite (mesh ground, ODE) is still to be checked.", size=8.8)
    d.h3("Wind (valid re-test)")
    d.p("The first test pushed on a link Gazebo had merged away, so no force was applied. Re-test "
        "with 9.2 / 37 / 83.2 N (10 / 20 / 30 m/s) at rest: 0 mm drift, no measurable roll. "
        "Driving at 0.3 m/s with 37 N: no side drift or heading change. Consistent with the hand "
        "check (grip limit about 140 N). The sim tyres have no sideways give, so real drift will "
        "be slightly higher.", size=8.8)
    d.h3("Stability guard (D1)")
    d.p("The DoF-demo flip was reproduced on Bullet: the robot drove onto a 41° nose-down spot, "
        "past its 35° fore/aft tip limit (short 281 mm wheelbase), and a steering swing lifted a "
        "rear wheel. The guard computes the tip margin per edge from the IMU, width and lift. "
        "Below 15° it slows and blocks narrowing, big steering swings and spins; below 5° it "
        "stops (widening and a slow straight back-out still allowed). With it, the same replay "
        "stops upright at 31°; normal driving is unchanged (96–99 % tracking).", size=8.8)
    d.h3("Triple-IMU fusion (3 × BMI088), offline self-test: pass")
    d.bullets([
        "Gyro noise 0.14°/s fused against 0.24°/s for one unit; learnt biases within 0.004°/s "
        "of the true ±1°/s offsets.",
        "A 5°/s step fault on one unit flagged 95 % of the time, and the unit recovered after "
        "it; shock spikes on another unit rejected; accelerometer within 0.13 m/s².",
        "Not yet wired into the launch (needs the three sim IMUs from the mount study).",
    ], size=8.8)
    d.h3("RQ1 analysis (static, literature μ)")
    d.p("Narrow is tip-limited at 14–19° safe side slope. Past a μ-dependent track (436 mm "
        "asphalt, 348 mm dirt, 262 mm grass) the robot slides before it tips, so the wide "
        "setting never raises the side-slope limit. Widening costs about 10 J. The controller "
        "therefore needs a μ estimate. Details in the research plan, draft 3.", size=8.8)

    d.h2("5. Navigation stack (Phases 2–6)")
    d.p("Flat test worlds, old Unitree L2 → /scan pipeline, sensor noise off. Raw results in "
        "masqiller_tests/nav/results/.", size=8.8, color=MUTED)
    d.table(["Phase", "Verdict", "Numbers"], [
        ["2 Wheel odometry", "**Pass**", "1–7 cm over 8 m squares; 10.3° yaw after 2 spins"],
        ["3 EKF (wheels + gyro)", "**Pass, noise-free**", "0.15° after 2 spins; 0.5 cm on the "
         "drive-and-turn square. Re-test with noise pending"],
        ["4 LiDAR /scan", "**Pass**", "Posts within 0.2–0.9 cm; outlines within 3–4 cm"],
        ["5 SLAM, walled world", "**Pass**", "≤ 6.3 cm along the loop; 3 walls 98–100 % mapped, "
         "1 wall 57 %"],
        ["5 SLAM, featureless world", "**Fail**", "0.11 m / 2.5° at the loop end"],
        ["6 Nav2, 10 goals", "**Partial (6/10)**", "Goals 1–4 within 6–10 cm. A 60 mm kerb is "
         "seen only by the ToFs at < 0.4 m; the robot dithers, odometry drifts about 0.5 m, later "
         "goals fail or end 0.8–1.0 m off"],
        ["6 Platform edge (250 mm)", "**Pass at 0.3 m/s, no margin**", "Stayed on in 3/3 runs, "
         "wheel contacts up to 26 mm past the edge line. Went over at 0.45 m/s: the cliff ToFs "
         "see only 4–13 cm ahead"],
    ], [0.25, 0.22, 0.53])

    d.need(320)
    d.h2("6. Simulation speed (A4)")

    def rtf(fig, rect):
        l, b, w, h = rect
        ax = fig.add_axes([l + w * 0.30, b + h * 0.13, w * 0.52, h * 0.74])
        cases = ["All sensors, full cascade", "All sensors, cascade stages",
                 "All sensors, cascade off", "No sensors, full cascade",
                 "2 ms step, full cascade", "2 ms step, cascade stages",
                 "Rubicon, ODE contact", "Rubicon, Bullet contact"]
        rest = [0.488, 0.571, 0.694, 0.549, 0.501, 1.038, 0.371, 0.381]
        drive = [0.434, 0.528, 0.63, 0.509, 0.474, 0.508, 0.354, 0.374]
        y = list(range(len(cases)))
        bh = 0.36
        ax.barh([i - bh / 2 - 0.02 for i in y], rest, bh, color=C1, label="At rest")
        ax.barh([i + bh / 2 + 0.02 for i in y], drive, bh, color=C2, label="Driving")
        for i in y:
            ax.text(rest[i] + 0.01, i - bh / 2 - 0.02, f"{rest[i]:.2f}", va="center",
                    fontsize=6.6, color=INK, family=FAMILY)
            ax.text(drive[i] + 0.01, i + bh / 2 + 0.02, f"{drive[i]:.2f}", va="center",
                    fontsize=6.6, color=INK, family=FAMILY)
        ax.axvline(0.9, color=MUTED, lw=0.9, ls=(0, (3, 2)))
        ax.text(0.89, len(cases) - 0.35, "flat-world target 0.9", ha="right", fontsize=7, color=MUTED,
                family=FAMILY)
        ax.set_yticks(y)
        ax.set_yticklabels(cases, family=FAMILY)
        ax.set_xlim(0, 1.15)
        ax.invert_yaxis()
        style_ax(ax)
        ax.yaxis.grid(False)
        ax.xaxis.grid(True, color="#eaeef2", lw=0.6)
        ax.set_title("Real-time factor (flat world unless noted; busy machine)", fontsize=8.2,
                     color=INK, loc="left", family=FAMILY)
        ax.legend(fontsize=7, frameon=False, loc="upper left", bbox_to_anchor=(1.01, 1.0),
                  labelcolor=INK)
    d.figure(200, rtf, "Figure 2. Benchmark (rtf2.sh, rtf3.sh), run while other sims kept the "
             "load average at 13–26, so the absolute values are rough. No case reaches 0.9 while "
             "driving. The belt cascade (18 follower joints) costs more than the sensors. Bullet "
             "costs no speed on Rubicon. A no-ToF case ran at load 23 and is left out.")

    d.h2("7. Ride height and auto-levelling")
    d.p("The lifts now raise the chassis 0 → 80 mm in 6.7 s (a DART limit/servo ordering "
        "problem had frozen them). On Rubicon's 11° slope the corner leveller brings the body "
        "from 11.2° to 1.2° pitch at rest. Slow-drive levelling (up to 0.15 m/s) about halves "
        "roll and pitch while driving compared with the old hold, with no tip in 11 runs. With "
        "the noisy IMU and the new attitude filter on Bullet: 10.7° → 3.0° at rest (one lift at "
        "its 80 mm limit).")


    d.h2("8. Hardware decisions (11 Dec)")
    d.table(["Part", "Decision", "By"], [
        ["Drive motor", "JGB37-520 12 V 330 rpm (owned); 107 rpm 1:56 recommended", "User / recommendation"],
        ["Steering and lifts", "NEMA 17 PR42HS40-1504-D steppers (open loop, no PID needed)", "User"],
        ["Motor driver", "L298N; a VNH5019-class MOSFET driver with current sensing recommended",
         "User / recommendation"],
        ["Battery", "3S LiPo (capacity not yet given; 2.2 Ah assumed)", "User"],
        ["2D lidar", "RPLIDAR A1M8 (360°, 0.15–12 m, 5.5 Hz) instead of the Unitree L2", "User"],
        ["IMU", "3 × BMI088, cross-checked by the fusion node", "User"],
        ["Cameras", "D435i at the front plus a rear camera (2 allowed); mounts left to us", "User / mount study"],
        ["Compute", "Jetson Orin Nano Super 8 GB (GPU segmentation and elevation mapping) + "
         "Teensy 4.1 (4 hardware encoder decoders, 1 kHz loops, micro-ROS)",
         "Us (the user left it open)"],
    ], [0.20, 0.56, 0.24])
    d.p("The physical lidar and cameras come later; everything above is modelled in the sim "
        "first. The motor model's electronics load was raised to 22 W.", size=8.8, color=MUTED)

    d.h2("9. Open issues")
    d.table(["Issue", "Proposed next step"], [
        ["Drive motor too weak: 330 rpm holds about 4–8.5°; the 11° Rubicon test spot is beyond it",
         "Bench-test one motor; switch to the 107 rpm (1:56) version or 24 V. Full 107 rpm ladder "
         "in progress."],
        ["L298N drops about 2.5 V at 1 A and cannot measure current",
         "VNH5019-class driver with current sensing (also a torque signal for stuck detection); "
         "the PID agent compares both."],
        ["A4: no configuration reaches RTF 0.9 while driving",
         "Yosemite core crop; cascade as stages for long runs; repeat on a quiet machine."],
        ["EKF passes only without sensor noise", "Re-test with sensor_noise:=datasheet and the "
         "IMU fusion."],
        ["Nav results used the L2; the A1M8 scan plane (about 0.53 m) sees walls and posts only",
         "Re-run Phases 4–6 with lidar:=2d; kerbs and steps must come from D435i depth."],
        ["60 mm kerb seen too late; cliff margin near zero at 0.3 m/s",
         "D435i depth in the costmap; per-wheel cliff ToFs (mount study v2); speed cap 0.3 m/s "
         "until then."],
        ["Yosemite still on the ODE contact checker", "Check wheel penetration there."],
        ["Springs bottom out with +6 kg (9.5 mm bump travel)",
         "Back the coilover collar off 8 mm (tested in sim: +6 kg then rests at +1 mm)."],
    ], [0.45, 0.55])

    d.h2("10. Work in progress (parallel agents, no results yet)")
    d.bullets([
        "**Path planning (Stage C):** elevation map from D435i depth (B4), traversability "
        "costmap layer (C2), dynamic footprint (C3), the kerb fix and a re-run of the 10 goals, "
        "then the Rubicon gate.",
        "**Vision (Stage E):** surface classifier on D435i colour images trained on Yosemite's "
        "ground-truth surface map (OpenCV); /perception/mu_ahead, the friction estimate RQ1 needs; "
        "a logger for self-supervised labels.",
        "**Slip and stuck detection (B5/D3):** gate is flagging a stuck wheel in < 0.5 s.",
        "**PID pre-tune:** wheel-speed PI with back-EMF feed-forward and anti-windup, tested in a "
        "1 kHz simulator on the motor model (330 vs 107 rpm, ±30 % plant uncertainty). Final "
        "gains after the bench test.",
        "**Sensor mount study:** A1M8 on a 57 mm spacer (360° clear at every width and lift), "
        "ToF aims, three IMUs on one plate, D435i moved to the deck front edge and pitched 30° "
        "down, rear camera and electronics space. Sim check running.",
        "**Yosemite crop:** world:=yosemite_core (meadow, forest, river only), target RTF ≥ 0.9.",
        "**RQ2 pilot:** escape strategies in the C8 pit and the C5 ditch; motor cases re-running "
        "after the fix.",
    ], size=8.8)

    d.h2("11. Needed from you")
    d.bullets([
        "A bench test of one drive motor: stall torque and current (a5/fit_motor.py).",
        "The LiPo capacity, and how the three BMI088s connect (SPI or I2C, to which board).",
        "Real-robot measurements M1–M13 (SENSOR_MOUNTS.md §7), the JGB37 encoder counts and the "
        "width-belt scale.",
    ], size=8.8)
    d.close()


if __name__ == "__main__":
    research_plan(os.path.join(OUT, "Masqiller_Research_Plan.pdf"))
    status_report(os.path.join(OUT, "Masqiller_Sim_Status_Report.pdf"))
    print("ok")
