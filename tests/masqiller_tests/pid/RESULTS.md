# masqiller wheel-speed PI: offline pre-tune (Teensy 4.1 + VNH5019, JGB37-520 330 / 107 rpm)

Date: 11 Dec 2026. Pure Python/numpy, no Gazebo. The plant uses the motor_model.py equations and the
motor_model.yaml constants, which are all **uncalibrated datasheet numbers**. These gains are a starting point for
the bench test, not final values. The firmware in `teensy/` is **untested on hardware**.

Hardware assumed (user decisions, 11 Dec):
- Teensy 4.1 (hardware quadrature decoders ENC1-4, FlexPWM 20 kHz at 12 bit).
- 2 x Pololu Dual VNH5019 as the primary driver; the L298N is kept as the comparison case.
- 4 x JGB37-520 12 V. The 330 rpm motor (1:18.8) is the one fitted; the 107 rpm (1:56) is the candidate.
- 3S LiPo, robot 14.96 kg, wheel r = 0.040 m, Nav2 cap 0.3 m/s (7.5 rad/s), ramp 0.6 m/s^2 (15 rad/s^2).

## 1. Main findings

1. **The motor limits are the binding constraint, not the controller.** Steady torque at full duty
   (`results/tables.md` "Capability", `plots/driver_capability.png`):
   - **330 rpm with the datasheet gearbox efficiency (eta 0.30)** cannot climb 5 deg at all with either driver
     (stall 0.099 N m < 0.158 N m needed). It cannot hold the 0.6 m/s^2 ramp near 0.3 m/s either (0.075 N m
     available, 0.130 N m needed).
   - **330 rpm with eta 0.6** (likely the real gearbox; the vendor stall torque implies eta ~0.27, which is
     implausible for a spur box):
     - with the VNH5019 it does the ramp, and climbs 5 deg up to 6.6 rad/s (0.26 m/s) at 11.1 V;
     - it holds 0.3 m/s on 5 deg only above ~11.7 V.
   - **107 rpm**: with the VNH5019 its no-load speed is only 10.3 rad/s at 11.1 V. It cannot follow the
     0.6 m/s^2 ramp near 0.3 m/s (0.074 N m left, 0.192 N m needed: its reflected rotor inertia doubles J). It
     climbs 5 deg only up to 4.3 rad/s (0.17 m/s).
   - **107 rpm "enc" listing (eta 0.44)**: about the same, slightly better.
   - **L298N**: costs 1.9 V + 0.65 ohm x I. With it:
     - the 330/eta-0.6 cannot climb 5 deg below a full pack;
     - the 107 rpm cannot reach 0.3 m/s below ~11.5 V.

   **Verdict:** VNH5019 + 330 rpm is the right pair for 0.3 m/s; 107 rpm only if top speed drops to ~0.2 m/s.
   Measure eta first: it decides whether the 330 rpm can climb at all.
2. **The gearbox makes the loop gain jump by 1/eta^2 when the motor is back-driven.** This happens while
   decelerating or going downhill: motor_model's gearbox gives tau_out = eta Ko i while driving and Ko i / eta
   while back-driven. That is 11x for eta 0.30 and 2.8x for eta 0.6.
   - Tuned for motoring alone, the braking branch goes unstable.
   - Tuned robustly without a schedule, wn ends at only 1-7 rad/s.
   - The fix: **scale the PI by eta^2 while the model current opposes the speed**. This raises the robust
     wn 2.5-10x (`no brake schedule` column in the gains table).
3. **Bandwidth is limited by the encoder at low speed and by the +-30 % plant uncertainty, not by the loop
   rate.**
   - The worst cases at 0.05 m/s are R -30 %, Kt +30 %, eta +30 %, where the high-frequency loop gain is 2.4x
     nominal.
   - Going from 100 Hz to 1 kHz raises wn only ~1.5x.
   - Two gain sets fix this: a low-speed set (margins incl. 0.05 m/s) and a high-speed set (margins at
     >= 0.10 m/s), blended over 0.075-0.10 m/s.
4. **Speed estimate.** The JGB37 encoder gives 827 counts/rev at 1:18.8, i.e. 165 counts/s at 0.05 m/s.
   - Counts per loop period (M) is unusable: 9-49 % rms error at 0.3 m/s. At 1 kHz it limit-cycles into
     bang-bang at 0.05 m/s (the wheel runs at 2.1x the command).
   - An M/T estimate over whole Hall cycles (multiples of 4 counts, which cancels the uneven Hall edges),
     with the hardware counter polled at 10 kHz (`MT_fast`), gives 1 % error at 0.05 m/s and no limit cycle,
     at any loop rate.
5. **Targets at 1 kHz with the VNH5019** (section 4):
   - **Met**, where the motor can physically do the move:
     - ramp overshoot < 5 % and steady error < 2 %;
     - stable over +-30 % and 9.9-12.6 V;
     - no limit cycle at 0.05 m/s.
   - **5 deg step load, < 10 % dip:**
     - met by the 107 rpm variants (6 % / 0.1-0.2 s);
     - not met by the 330/eta-0.6 with PI + FF alone (14 % / 0.29 s);
     - met by the 330/eta-0.6 with the **VNH5019 current-sense load feed-forward** on the dip (9.3 % / 0.21 s
       nominal; 9.3 % / 0.36 s worst over +-30 %);
     - met by the 330/eta-0.6 with PI alone once the bench test narrows the uncertainty to +-10 % (10 % / 0.18 s).
   - A real slope entry (load building up over the 0.4 m wheelbase) gives a 1 % dip.
6. **Current feedback (VNH5019).**
   - **Keep:** a current-sense **load-torque estimate**, published for the stuck/slip detector, plus its use as
     a load feed-forward (gain 0.5) for opposing loads only.
   - **Not recommended:** an inner current loop. It does not help here: the electrical pole is 10-50x above the
     speed loop, and the CS only sees the high-side current.
   - The sensed torque is immune to the R error, which also covers the +40 % hot winding. The voltage-model
     estimate is 27 % off at R +30 %. Both carry the eta error.

## 2. Plant and method

Simulator: `wheelsim.py`. One wheel, plant at max(1 kHz, 4 x loop rate):
- DC motor: back-EMF Ko w, R, electrical lag te = 2 ms, Coulomb friction from I0 plus rolling 0.03 N m, with
  stiction 1.2x.
- Gearbox with the eta / 1/eta branches.
- J = m r^2/4 + J_wheel + J_rotor N^2:
  - 0.00666 kg m^2 at 1:18.8;
  - 0.0108 kg m^2 at 1:56 (the rotor inertia is a placeholder, and at 1:56 it is 43 % of J).
- Driver: V = duty x (V_batt - V_d0) - R_drv i, sign-magnitude with brake in the off phase:
  - VNH5019: V_d0 = 0, R_drv 0.05 ohm;
  - L298N: V_d0 = 1.9 V, R_drv 0.65 ohm.
- 3S pack with 0.09 ohm and 4-motor + electronics load.
- 12-bit PWM.
- Encoder: 11 PPR x4 with an uneven Hall pattern (A duty 46 %, B at 75 deg).
- VNH5019 current sense: high-side only, 0.14 V/A into a 12-bit ADC (5.8 mA/LSB), +-20 mA noise.
- Loads: slope step +-0.128 N m, slope ramp-in over 0.4 m, kerb (0.30 N m for 0.15 s, then 0.10 N m for 0.4 s).
- Battery sag 12.6 -> 11.1 V.

Controller: `WheelPI`, mirrored 1:1 in the firmware.
- Output in volts at the motor:
  u = Ko w_ref + R (I0 + (tau_roll + J a_ref) / (Ko eta)) + Kp e + I  (+ current-sense load FF),
  duty = u / (V_batt_measured - V_d0)  (voltage compensation).
- Clamping anti-windup at |duty| = 1.
- Braking-branch scale eta^2.
- Low/high gain sets.
- Setpoint weight b = 1.
- Firmware slew 18.75 rad/s^2 on the 100 Hz command staircase, with a low-passed acceleration FF.

Tuning (`tune.py`):
1. **Identify** K [rad/s per V] and tau with a simulated on-ground step-duty test (duty steps between ~0.15 and
   ~0.25 m/s, first-order fit with `a5/fit_motor.py:fit_first_order`). The identified values match the model
   within 1-3 % (`results/tables.md`).
2. **Pole placement** on that first-order plant: s^2 + 2 zeta wn s + wn^2 with zeta = 1, giving
   **Kp = (2 wn tau - 1)/K and Ki = wn^2 tau/K**.
3. **Choose wn** as the largest value whose **worst-case** margins stay >= 45 deg / 6 dB over:
   - R, Kt, eta each x {0.7, 1, 1.3} (27 plants);
   - both gearbox branches;
   - speeds 0.05/0.15/0.3 m/s for the low set, 0.10/0.15/0.3 m/s for the high set.

   The linearised sampled loop is L = PI(z) ZOH(s) K/((tau s+1)(te s+1)) e^{-s d_est}, where d_est is the M/T
   window delay at that speed.
4. **Time-domain checks** on the nonlinear simulator, then a Monte Carlo over the 8 corners of +-30 % plus
   nominal, x OCV 12.6/11.1/9.9 V (27 runs per design).

## 3. Gains (VNH5019 = primary; L298N rows in `results/tables.md` and `teensy/wheel_pi/gains.h`)

Units: Kp [V/(rad/s)], Ki [V/rad], applied to u in volts. Braking-branch scale = eta^2:
- 0.088 for 330;
- 0.36 for 330_eta06;
- 0.065 for 107;
- 0.19 for 107_enc.

PM/GM are the worst over the uncertainty set and both branches. The nominal column is the high set, motoring,
0.15 m/s.

| motor | loop Hz | wn without brake schedule | LOW set wn / Kp / Ki | worst PM / GM | HIGH set wn / Kp / Ki | worst PM / GM | nominal PM / GM / wc [rad/s] |
|---|---|---|---|---|---|---|---|
| 330 | 100 | 1.0 | 6.6 / 8.93 / 30.5 | 47 / 7.1 | 9.4 / 12.93 / 62.6 | 48 / 7.8 | 64 / 17.3 / 19.5 |
| 330 | 200 | 1.0 | 7.2 / 9.80 / 36.5 | 48 / 7.3 | 11.3 / 15.54 / 89.6 | 48 / 7.7 | 65 / 17.7 / 23.2 |
| 330 | 500 | 1.1 | 8.6 / 11.79 / 52.3 | 46 / 6.9 | 13.5 / 18.66 / 128.3 | 46 / 7.2 | 64 / 17.6 / 27.6 |
| 330 | 1000 | 1.1 | 9.4 / 12.93 / 62.6 | 45 / 6.9 | 14.8 / 20.44 / 153.6 | 46 / 7.3 | 64 / 17.4 / 30.1 |
| 330_eta06 | 100 | 2.9 | 7.2 / 4.64 / 17.9 | 47 / 6.5 | 10.3 / 6.79 / 36.7 | 47 / 6.9 | 64 / 16.8 / 20.8 |
| 330_eta06 | 200 | 3.2 | 7.9 / 5.11 / 21.4 | 47 / 6.5 | 12.4 / 8.19 / 52.6 | 47 / 6.7 | 64 / 17.1 / 24.8 |
| 330_eta06 | 500 | 3.5 | 8.6 / 5.62 / 25.6 | 49 / 6.9 | 13.5 / 8.99 / 62.9 | 48 / 7.0 | 65 / 17.9 / 26.9 |
| 330_eta06 | 1000 | 3.8 | 9.4 / 6.18 / 30.7 | 49 / 6.8 | 14.8 / 9.86 / 75.3 | 48 / 7.1 | 65 / 17.7 / 29.5 |
| 107 | 100 | 2.7 | 13.5 / 10.56 / 78.2 | 48 / 7.3 | 14.8 / 11.64 / 93.6 | 45 / 6.8 | 61 / 14.3 / 29.3 |
| 107 | 200 | 2.7 | 16.2 / 12.83 / 112.0 | 49 / 7.5 | 17.7 / 14.13 / 134.1 | 47 / 7.1 | 61 / 14.8 / 35.1 |
| 107 | 500 | 2.9 | 19.4 / 15.56 / 160.5 | 47 / 7.3 | 21.2 / 17.11 / 192.0 | 46 / 7.1 | 61 / 14.8 / 42.0 |
| 107 | 1000 | 3.2 | 21.2 / 17.11 / 192.0 | 46 / 7.1 | 21.2 / 17.11 / 192.0 | 48 / 7.8 | 62 / 15.5 / 42.0 |
| 107_enc | 100 | 5.0 | 14.8 / 6.68 / 56.7 | 50 / 7.0 | 16.2 / 7.40 / 67.8 | 46 / 6.5 | 61 / 13.9 / 31.1 |
| 107_enc | 200 | 5.5 | 17.7 / 8.19 / 81.2 | 49 / 7.1 | 19.4 / 9.05 / 97.1 | 46 / 6.7 | 61 / 14.2 / 37.5 |
| 107_enc | 500 | 6.0 | 21.2 / 10.00 / 116.2 | 47 / 6.9 | 21.2 / 10.00 / 116.2 | 49 / 7.5 | 62 / 15.1 / 40.9 |
| 107_enc | 1000 | 6.6 | 21.2 / 10.00 / 116.2 | 50 / 7.5 | 23.2 / 11.03 / 139.1 | 48 / 7.3 | 61 / 14.9 / 44.7 |

The L298N gains are within ~10 % of these (same K, R 10.65 vs 10.05 ohm). The `no brake schedule` column shows
the robust wn without the eta^2 braking scale: 1.0-6.6 rad/s.

**Loop rate.** wn grows 6.6 -> 9.4 (low set) and 9.4 -> 14.8 (high set) from 100 Hz to 1 kHz for the 330 rpm,
and 13.5 -> 21 for the 107 rpm. Recommendation: run at **1 kHz**. It is free on the Teensy, gives the best
margins, and with 1 kHz ticks even the plain tick-timestamped M/T estimate works. 200 Hz is acceptable if the
counter is polled at 10 kHz for timestamps.

## 4. Results against the targets (VNH5019, 1 kHz, nominal plant, OCV 11.7 V unless noted)

| target | 330 (eta 0.30) | 330_eta06 | 107 | 107_enc |
|---|---|---|---|---|
| Nav2 ramp to 0.3 m/s: overshoot < 5 % | 0.4 % (but 0.84 s at full duty: torque-limited) | **3.0 %** | 0.2 % (0.51 s at full duty) | 0.6 % |
| steady error < 2 % | 0.0 % | **0.0 %** | 0.0 % | 0.3 % |
| ramp, Monte Carlo (feasible runs) | 2.0 % / 0.0 % (2 of 27 feasible) | **2.9 % / 0.0 % (10 of 27)** | none feasible (cannot reach 0.3 m/s at 0.6 m/s^2) | 3.2 % / 0.0 % (2 of 27) |
| 5 deg step at 0.15 m/s: dip < 10 %, recovered < 0.3 s | cannot climb (stalls) | 14 % / 0.29 s; **9.3 % / 0.21 s with CS load FF**; MC worst 14 % / 0.49 s, with CS FF 9.3 % / 0.36 s | **6 % / 0.17 s** (MC 8 % / 1.3 s, 11 of 27 feasible) | **6 % / 0.12 s** (MC 8 % / 0.27 s) |
| 5 deg step at 0.3 m/s | cannot climb | 8 % dip, then torque-limited (holds ~92 % at 11.7 V) | cannot (40 %) | 10 %, torque-limited |
| 5 deg entered over 0.4 m (realistic), 0.15 m/s | stalls | 1 % | 0 % | 0 % |
| 5 deg downhill step at 0.15 m/s | 12 % / 0.51 s | 20 % / 0.35 s (MC 33 %) | 5 % / 0.33 s | 6 % / 0.24 s |
| 0.05 m/s, no limit cycle (true speed p-p) | 0 % | **0 %** (MC <= 1 %) | 0 % | 0 % |
| kerb at 0.15 m/s (0.30 N m for 0.15 s): min speed / overshoot after | stalls, rolls back | 0.26 rad/s / +8 % | 1.86 rad/s / +4 % | 2.99 rad/s / +5 % |
| battery sag 12.6 -> 11.1 V at 0.24 m/s | < 0.1 % | < 0.1 % | 0.2 % | 0.2 % |
| worst-case PM / GM (linear, +-30 %, both branches) | 45 deg / 6.9 dB | 48 deg / 6.8 dB | 46 deg / 7.1 dB | 48 deg / 7.3 dB |

Full per-rate / per-driver results: `results/tables.md`, sections "Time-domain checks" and "Robustness Monte
Carlo". The Monte Carlo reports the worst case only over the runs the motor can physically do (n feasible of
27). In the infeasible runs (weak-motor corner at 9.9 V) the wheel saturates at full duty with no windup, and
recovers when the load or command allows.

Notes:
- **Robustness.** No run diverged.
  - The only sustained oscillation is a bounded +-3 % chatter, 5 deg downhill, for the 330/eta-0.30 in its
    high-gain corner (R -30 %, Kt +30 %, eta -30 %): the gearbox branch switch.
  - It goes away once R and Kt are bench-identified. It does not occur with eta 0.6.
- **Step overshoot.** The raw small step (0.15 -> 0.18 m/s, no slew) overshoots 5-17 % of the step, which is
  only 1-3 % of the speed. This comes from the PI zero. Nav2-shaped commands (ramp) stay <= 3 %.
- **Downhill step at 0.05 m/s.** Speed rises to 2x for ~1 s because gravity accelerates the wheel faster than
  the low-speed set reacts. A real slope entry at 0.05 m/s takes 8 s over the wheelbase and gives a 3-6 % error.
- **Battery.** The sag test (12.6 -> 11.1 V in 2 s at 0.24 m/s) stays within 0.5 % with or without voltage
  compensation: the integrator absorbs it. Compensation changes the ramp overshoot at 9.9 / 12.6 V by < 0.3 percentage points.
  It is kept because it keeps the FF and the loop gain independent of the pack voltage, at no cost.

## 5. Side studies (`analysis.py`, `results/studies.json`)

**Speed estimator** (330/eta-0.6, chosen gains):

| loop | estimator | 0.05 m/s: true speed p-p | duty std | meas. error rms | 0.3 m/s: meas. error rms | duty std |
|---|---|---|---|---|---|---|
| 200 Hz | M (counts / period) | 5 % | 0.255 | 45 % | 9.3 % | 0.358 |
| 200 Hz | MA (20 ms window) | 4 % | 0.076 | 13 % | 2.1 % | 0.116 |
| 200 Hz | MT_tick (counter read per tick) | 7 % | 0.040 | 7 % | 7.7 % | 0.247 |
| 200 Hz | **MT_fast (counter polled at 10 kHz)** | **0 %** | 0.001 | 0 % | 0.3 % | 0.016 |
| 1 kHz | M | wheel runs at 2.1x (bang-bang limit cycle) | 0.953 | 289 % | 49 % | 0.555 |
| 1 kHz | MA | 1 % | 0.092 | 14 % | 2.1 % | 0.141 |
| 1 kHz | MT_tick | 1 % | 0.013 | 2 % | 2.8 % | 0.186 |
| 1 kHz | **MT_fast** | **0 %** | 0.001 | 0 % | 0.2 % | 0.014 |

MT_isr (exact edge timestamps, no ISR jitter modelled) is ideal in the sim (0 % error). The 100 / 500 Hz rows
are in `results/tables.md`. The window is a whole number of Hall cycles: before that fix, 5-count windows at 1 kHz
showed a 4-count ripple. The "1 count / age" decay bound needs a 1.25x margin for the uneven edges, or it clips
the estimate by 8 % now and then.

**Anti-windup** (raw 0 -> 0.3 m/s step and kerb at 1 kHz): clamping 1 % overshoot / +8 % after the kerb;
back-calculation (Tt = Kp/Ki) 4.6 % / +17 %; none 63 % / +111 %. Clamping is used.

**Derivative term:** not used. Kd 0.1 V s/rad (5 ms filter) cuts the 5 deg dip only 14.2 -> 13.0 % and
triples the duty noise at 0.05 m/s. The plant is first order, so pole placement needs no D.

**Setpoint weight:** b = 1. With b < 1 the P term carries a large offset, and the braking-branch gain switch then
bumps it: duty std rose to 0.7 in one corner.

**VNH5019 current feedback** (1 kHz):

| motor | CS load FF gain | 5 deg up 0.15 m/s dip / rec | Monte Carlo worst (feasible) | downhill 0.15 dip | 0.05 m/s p-p (MC worst) |
|---|---|---|---|---|---|
| 330_eta06 | 0 | 14.2 % / 0.29 s | 14.2 % / 0.49 s | 20 % | 0 % (0.2 %) |
| 330_eta06 | **0.5** | **9.3 % / 0.21 s** | **9.3 % / 0.36 s** | 18 % | 2 % (5.4 %) |
| 330_eta06 | 0.8 | 7.8 % / 0.13 s | - (loop gain g R_nom / R_true > 1 at R -30 %: not used) | 18 % | 4 % |
| 107_enc | 0 | 5.7 % / 0.12 s | 7.6 % / 0.27 s | 6 % | 0 % (0.5 %) |
| 107_enc | **0.5** | **4.3 % / 0.06 s** | **5.7 % / 0.22 s** | 5 % | 2 % (2.5 %) |

Gain 0.5 is the firmware default with the VNH5019 (`DOB_GAIN`).

- The CS-based **load-torque estimate** (tau_hat = Ko eta i - J dw/dt, 20 ms filter) is the input for the
  stuck/slip detector. On a 5 deg slope at 0.15 m/s (true 0.174 N m, 330/eta-0.6):
  - with the current sense it reads 0.173, and 0.172 with R +30 %;
  - from duty, V_batt and speed without a sensor it reads 0.174, but **0.221 with R +30 %**;
  - both read 0.216 with eta -30 %.

  Practical rules for the detector:
  - put its thresholds on the sensed current (A), or on torque after eta is bench-calibrated;
  - stuck = high current / tau_hat with |w| ~ 0;
  - slip = low tau_hat with speed error.
- **CS limitation:** the VNH5019 CS mirrors the high-side MOSFET. While the motor brakes (downhill,
  deceleration) the current recirculates through the low side and the CS reads ~0. The estimator therefore
  falls back to the model current when the model says "braking", and the load FF only acts on loads opposing
  the motion. An ungated FF made the speed chatter downhill (sim).
- **Inner current loop:** not recommended.
  - The electrical lag (te = 2 ms in the yaml; likely 0.2-0.5 ms, see section 8) is 10-50x faster than the
    speed loop crossover (20-65 rad/s).
  - The speed loop is limited by encoder delay and plant uncertainty, which a current loop does not change.
  - The unidirectional, pulsed CS makes an inner loop awkward.
  - Stall current is (12.6 V / 10 ohm) 1.25 A against the 12 A rating, so no current limiting is needed. Motor
    thermal protection at stall belongs in the stuck detector, e.g. derate after > 2 s at > 1 A.

**VNH5019 vs L298N** (same gains method, `plots/*_330_eta06_l298n.png`). With the VNH5019:
- +1.9 V + 0.6 ohm x I more at the motor;
- stall torque +31 % (330/eta-0.6: 0.199 vs 0.152 N m at 11.1 V);
- 5 deg climbing speed 6.6 vs 0 rad/s at 11.1 V;
- current sensing for free;
- the gains barely change.

With the L298N:
- the 330/eta-0.6 spends 0.45 s of the ramp at full duty (VNH5019: 0.05 s);
- the 107 rpm misses 0.3 m/s at 11.7 V.

## 6. Teensy reference code (`teensy/wheel_pi/`, UNTESTED ON HARDWARE)

- `wheel_pi.ino` drives all 4 wheels:
  - QuadEncoder ENC1-4 (hardware x4), polled by a 10 kHz IntervalTimer that timestamps count changes;
  - M/T speed over whole Hall cycles (>= 4 counts, >= 8 ms);
  - fixed-rate control on a second IntervalTimer (LOOP_HZ, default 1 kHz);
  - the PI + FF + clamping + eta^2 braking schedule + low/high gain sets + voltage compensation + CS load
    estimate / FF;
  - VNH5019 outputs: INA/INB direction, PWM on the PWM pin at 20 kHz / 12 bit;
  - EN/DIAG as the fault input, CS on A0-A3, V_batt divider on A8;
  - command timeout 0.5 s, 9.9 V cut-off latch.
- Comms:
  - `USE_MICRO_ROS 1`: micro-ROS over USB. Subscribes to `/wheel_controller/commands` (Float64MultiArray
    FL FR RL RR rad/s, the sim's topic). Publishes `/wheel_controller/feedback` at 50 Hz: speed x4, duty x4,
    current x4, load torque x4, V_batt, flags.
  - `USE_MICRO_ROS 0`: a text-protocol stub, including the open-loop ID mode used by the bench test.
- **Brake vs coast: brake-to-GND in the PWM off phase** (VNH5019 INA != INB with PWM low means both low sides
  on). Why:
  - the average voltage is duty x V_batt independent of current, which is the linear plant the gains assume;
  - the current stays continuous;
  - braking is available for deceleration and downhill without a mode switch.

  Coast (fast decay) gives a load-dependent duty -> voltage gain and no braking. At zero command or timeout
  the code sets INA = INB = 0, a dynamic brake, so the robot creeps instead of rolling away on a slope. EN low
  (coast) is left for a deliberate "push by hand" mode.
- `gains.h` is generated by `gen_gains.py`. Select with `MOTOR_VARIANT` (0 330, 1 330_eta06, 2 107,
  3 107_enc), `DRIVER_VNH5019` (1/0) and `LOOP_HZ` (100/200/500/1000).
- Wiring cautions:
  - Teensy pins are 3.3 V only: power the VNH5019 logic and the Hall encoders from 3.3 V.
  - Check the encoder pins against the QuadEncoder XBAR pin list.
  - Add ~1 uF on each CS line to average the 20 kHz PWM.
  - L298N build: ENA-PWM gives coast in the off phase (see the comment in the code).

## 7. Bench identification and what to re-tune

**Quick K / tau test (10 min):** `bench_identify.py`. Self-test passes: K +0.2 %, tau +0.4 % on a synthetic log
with R +15 %, Kt -8 %, eta -10 %.
1. Robot **on the floor**, wheels straight, ~3 m clear, USB to the laptop, firmware with `USE_MICRO_ROS 0`.
2. Send:
   1. `l 1` (1 kHz CSV log of wheel 0: time, duty, vbatt, wheel_speed, current);
   2. `D 0.30`, wait 4 s;
   3. `D 0.37`, wait 4 s;
   4. `D 0.30`, wait 4 s;
   5. `D 0`, then `D`, then `l 0`.

   Pick the two duties so the robot moves at ~0.15 and ~0.25 m/s; both must be well above breakaway.
3. Run `python3 bench_identify.py log.csv --variant jgb37_520_12v_330rpm --driver vnh5019 --rate 1000`. It:
   - fits each duty segment (first order, `fit_first_order` from `a5/fit_motor.py`);
   - prints K, tau and the PI gains from the same pole placement with tune.py's wn;
   - prints the margins over K, tau x 0.7-1.3 plus the braking branch;
   - prints the `gains.h` line.
4. Because the log has the CS current, it also writes `<log>_fitmotor.csv` (time, voltage = duty x V_batt,
   current, wheel_speed) for `a5/fit_motor.py` (R, Ko, I0).
5. Do the drum/torque steps of `a5/BENCH_PROCEDURE.md` with the wheel in the air to get **eta and J**. Paste
   the `bench_fit` block into motor_model.yaml, add `jgb37_520_12v_330rpm` -> `bench_fit` to `VARIANTS` in
   tune.py, and re-run `tune.py`, `gen_gains.py`, `analysis.py`.
6. A wheel-in-the-air step gives the same K but a much shorter tau: J then excludes the vehicle share. Use the
   on-ground test for the loop, or scale by (J_air + m r^2/4) / J_air.

**Re-tune after the bench, in this order:**
1. **eta.** Sets `BRAKE_SCALE = eta^2`, the FF, and whether the 330 rpm can climb 5 deg at all. If eta ~0.3 is
   real, change motor or ratio.
2. **K, tau on the ground** (bench_identify). If either is off by > 10 % from the model, re-run tune.py with
   the bench variant.
3. **Shrink the uncertainty.** With R, Kt, eta known to +-10 %, the same rules give a high-set wn of 23 vs
   15 rad/s for 330/eta-0.6. That gives a 5 deg dip of 10 % / 0.18 s without current FF
   (`results/tables.md`, "After the bench test").
4. **TAU_ROLL_FF.** From the mean duty at a constant 0.15 m/s on the floor: tau = Ko eta (i - I0).
5. **CS calibration.** Offset at duty 0; scale with a known load or a DMM. Check that the CS reads ~0 while
   braking.
6. **Encoder.** Check the Hall pattern (scope A/B duty and phase). If the speed shows a 4-count ripple, raise
   MIN_SPAN_US.
7. **Wheel signs.** Set `dir` per wheel, and per-wheel deviations if the motors differ by > 10 %.
8. **te = L/R.** Measure it from the current step at stall. A shorter te only improves margins.

## 8. Model caveats and discrepancies found

- motor_model.yaml `electrical_time_constant_s: 0.002` says "(~2-5 mH / 10 ohm)". That ratio is 0.2-0.5 ms, not
  2 ms. The simulator uses 2 ms, which is conservative.
- VNH5019 CS into the Teensy ADC: 3.3 V / 4096 / 0.14 V/A = **5.8 mA/LSB** (not 1.9 mA); modelled as 5.8 mA.
- The vendor stall torques imply eta ~0.27-0.30 for every JGB37 ratio. This is the biggest uncertainty in the
  whole analysis.
- The rotor inertia (1.5e-6 kg m^2) is a placeholder. At 1:56 it is 43 % of J and sets tau and the 107 rpm's
  acceleration limit.
- The slope entry over 0.4 m assumes a ~0.4 m wheelbase; the URDF value was not looked up.
- The 0.6 m/s^2 ramp at 7.5 rad/s needs J a + rolling = 0.130 N m (330) or 0.192 N m (107) **per wheel**. This
  assumes the four wheels share the vehicle inertia equally.
- `~/swerve_metrics/PROGRESS_LOG.md` was not updated, because this task was restricted to `pid/`. Suggested
  entry: see the end of this file.

## 9. Files

- `wheelsim.py`: plant, encoder, estimators, `WheelPI` (Python mirror of the firmware), closed-loop runner.
- `tune.py`: identification, pole placement, worst-case margin search, scenarios, Monte Carlo; writes
  `results/summary.json`. Run `python3 tune.py [--reuse]`, 4 worker processes.
- `analysis.py`: side studies and all plots; writes `results/studies.json`. Then run `report.py`, which writes
  `results/tables.md`.
- `dob_robust.py`: current-FF robustness Monte Carlo; writes `results/dob_robust.json`.
- `gen_gains.py`: writes `teensy/wheel_pi/gains.h`.
- `bench_identify.py`: bench step-duty fit plus gains; `--selftest`.
- `teensy/wheel_pi/wheel_pi.ino`, `teensy/wheel_pi/gains.h`: reference firmware.
- `plots/`:
  - `ident_step_duty.png`, `bode_vnh5019.png`, `driver_capability.png`, `robust_ramp_vnh5019.png`,
    `antiwindup_330_eta06_vnh5019.png`;
  - per motor `{step,ramp,slope,lowspeed,battery_kerb}_<motor>_vnh5019.png`;
  - the same for `330_eta06_l298n`.

Suggested PROGRESS_LOG entry: "11 Dec: wheel PI pre-tuned offline (pid/). VNH5019 + 330 rpm, 1 kHz, M/T
encoder estimate, eta^2 braking schedule, two gain sets, clamping AW, CS load FF 0.5. 330 rpm meets the 5 deg
target only if eta ~0.6 (bench!). 107 rpm cannot do 0.3 m/s. Next: bench step-duty test (bench_identify.py) +
eta torque steps, then re-tune."
