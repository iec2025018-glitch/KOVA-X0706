# 46. Chassis width sensor (31 Dec, opt-in)

**Why:** nothing on the designed rover measures the width. The width stepper is open loop, so a stall or belt slip
goes unnoticed. In the sim the width came from exact joint states.

**What:** 500 mm potentiometer draw-wire between the two arms (base_link x -0.190, z 0.160; 59 mm clearance to the CAD
meshes, all widths / lifts / steering angles).
- masqiller_description: `scripts/width_sensor_core.py` (error model + check), `width_sensor_sim.py`, `width_check.py`
  (publishes `/width_measured` only while valid; gate that holds the width on a fault), `launch/width_sensor.launch.py`,
  URDF arg `width_sensor` (default false, also added to `tools/gen.py`), `test/test_width_sensor.py`.
- Firmware: `masq_core/src/width_sensor.h` + `test/host/test_width_sensor.cpp`; hardware.yaml comment (ADS1115 on Wire2).
- Shopping list: sensor, ADC, pull-down resistor.

**Error model:** linearity +-1.25 mm and 0.3 mm resolution from the Micro-Epsilon wireSENSOR catalogue (WPS-500-MK30
P25 class); 0.15 mm rms noise and perfect two-point calibration are assumptions. Result: error below 2 mm in the model.

**Faults caught:** broken wire or lead, out of range, jump, silence, disagreement with the step count > 5 mm for 0.3 s
(slip, stall, wrong saved position). Faults latch until `/width_sensor/reset`.

**Tested:** 11 Python fault tests, 7 C++ cases, the two nodes live with a fake joint publisher (healthy 0.535 m against
0.536 true; broken wire -> nothing published, width held).

**Not done / limits:** no Gazebo run; not in the spawn launch; the reconfiguration program still reads joint states,
not /width_measured; the hold needs swerve_driver remapped to /track_width_offset_checked; firmware not wired (no ADC
driver or protocol field); no bracket or cover; a stuck reading is invisible until the width moves > 5 mm; one total
width, not each arm; not "mistake-free".

**Found on the way:** running `tools/gen.py` would drop the hand-added `fork_collision` block of change 41 from the URDF.

Undo: nothing to undo when off; remove the files above to delete.
