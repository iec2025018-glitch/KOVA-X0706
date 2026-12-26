# 41. Night check: fork plate switch and fault detector crash (26 Dec)

## fault_detector.py
- **Change:** the dictionary `self.timers` is now `self.onset`.
- **Why:** in ROS 2 Lyrical `Node.timers` is a read-only property, so the node died in `__init__`. It had never run on this ROS version.
- **Check:** paired jam test on 0-15 deg (see SIM_CHECK_REPORT_20261226).

## masqiller.urdf.xacro: fork_collision (default false)
- **Change:** optional box 133 x 21 x 27 mm on each wheel carrier, bottom 13 mm above ground, taken from the carrier meshes.
- **Why:** the mesh has this plate and the sim ignored it. With it solid, the 40 and 80 mm kerb climbs fail and a 20 mm kerb stops the robot.
- **Why off by default:** every earlier result was made without it, and the real part has not been measured.
- **Check:** default xacro output identical to before; with the switch there are 4 extra collision boxes.

**Update 26 Dec 22:00:** `fork_collision` now defaults to **true** (the rover is not built, so the CAD is the reference). `fork_collision:=false` or `MASQILLER_FORK_COLLISION=false` gives the earlier model. Results recorded before this used the plate off.
