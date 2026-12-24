# Motor-derived climb limit (reconfig_core.climb_limit_from_motor; MODEL)

| variant | label | source | mass_kg | eta | stall_tau_nm | climb_deg_at_0.00 | climb_deg_at_0.10 | climb_deg_at_0.30 | climb_deg_at_0.50 | climb_deg_at_0.75 |
|---|---|---|---|---|---|---|---|---|---|---|
| jgb37_520_12v_330rpm | JGB37-520 330 rpm (catalogue eta) | datasheet | 14.96 | 0.297 | 0.0987 | 3.5 | 3.2 | 2.6 | 2.1 | 1.4 |
| jgb37_520_12v_330rpm | JGB37-520 330 rpm (catalogue eta) | datasheet | 16.3 | 0.297 | 0.0987 | 3.2 | 2.9 | 2.4 | 1.9 | 1.3 |
| jgb37_520_12v_330rpm_eta06 | JGB37-520 330 rpm, eta 0.6 (what-if) | datasheet | 14.96 | 0.6 | 0.1992 | 7.0 | 6.5 | 5.4 | 4.2 | 2.9 |
| jgb37_520_12v_330rpm_eta06 | JGB37-520 330 rpm, eta 0.6 (what-if) | datasheet | 16.3 | 0.6 | 0.1992 | 6.4 | 5.9 | 4.9 | 3.9 | 2.6 |
| jgb37_520_12v_107rpm_enc | JGB37-520 107 rpm enc. | datasheet | 14.96 | 0.436 | 0.4298 | 15.3 | 11.5 | 4.1 | 0.0 | 0.0 |
| jgb37_520_12v_107rpm_enc | JGB37-520 107 rpm enc. | datasheet | 16.3 | 0.436 | 0.4298 | 14.0 | 10.6 | 3.8 | 0.0 | 0.0 |
| ga37_555_12v_200rpm_enc | GA37-555 200 rpm (placeholder) | placeholder | 14.96 | 0.455 | 1.0605 | 40.6 | 34.5 | 23.4 | 13.2 | 1.0 |
| ga37_555_12v_200rpm_enc | GA37-555 200 rpm (placeholder) | placeholder | 16.3 | 0.455 | 1.0605 | 36.6 | 31.3 | 21.4 | 12.1 | 0.9 |
| gm37_555pm_12v_250rpm_enc | GM37-555PM 250 rpm (sim default) | datasheet | 14.96 | 0.516 | 1.6847 | 90.0 | 67.8 | 45.4 | 29.9 | 13.3 |
| gm37_555pm_12v_250rpm_enc | GM37-555PM 250 rpm (sim default) | datasheet | 16.3 | 0.516 | 1.6847 | 71.5 | 58.2 | 40.8 | 27.2 | 12.2 |
| gm37_555pm_12v_160rpm_enc | GM37-555PM 160 rpm | datasheet | 14.96 | 0.513 | 2.6188 | 90.0 | 90.0 | 55.7 | 17.8 | 0.0 |
| gm37_555pm_12v_160rpm_enc | GM37-555PM 160 rpm | datasheet | 16.3 | 0.513 | 2.6188 | 90.0 | 90.0 | 49.3 | 16.3 | 0.0 |

- Pure function of motor_model.yaml: no simulation. 0.00 m/s = hold (stall line).
- All motor constants are datasheet/placeholder values (yaml `uncalibrated`), not bench fits.
- Grip (atan mu), tip and gearbox back-drive caps are NOT applied here; the policy applies them on top. 90.0 = asin clipped at 1: the motor out-pulls gravity, so grip (36.7 deg at mu 0.8) is the real limit.
- 14.96 kg = URDF base; 16.3 kg = with the large battery (reconfig_core CLIMB_FALLBACK comment). Check the URDF mass before quoting.
