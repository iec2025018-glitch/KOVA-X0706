# masqiller sim speed (RTF) study — rtf_opt/

Status: IN PROGRESS (numbers below are filled in as the runs finish).

## Method
- `harness_rtf.sh`: headless world + masqiller, ROS_DOMAIN_ID 98, GZ_PARTITION rtfopt_<tag>, cleanup by process group
  and /proc environ only. `RTF_CAP=0 STEP=<s>` uncaps a running world through `/world/<w>/set_physics`.
- `rtf_prof.py`: phases rest / straight (vx 0.3) / arc (vx 0.3, wz 0.4) / slalom (vx 0.3, vy ±0.15 every 2 s).
  Per phase: RTF from the server's own `/world/<w>/stats` (sim and real time of the server), CPU-seconds per
  SIM-second of every process of the run (gz server split into main thread = physics + systems, the hottest other
  thread = sensor rendering, rest), Python-node topic rates per sim-second.
- Profile worlds (`mkworlds.py` -> `worlds/flat_*.sdf`): the flat masqiller_test world (../flat_2ms.sdf) with
  `real_time_factor 0` (uncapped), so the numbers are the machine's capacity, not the 1.0 cap.
- `prof_batch.sh <list>`: every timing run of a list inside ONE exclusive sim_gate hold (EXCL=0: accuracy runs,
  normal gate per launch).
- Accuracy: `step_test.py` (slip_test scenarios flat/step_60/step_75/low_mu without EKF, gz ground-truth pose),
  `../slope_test.py` (slope ladder, motor model), `../yos_pen_test.py` (Yosemite meadow sinking).
