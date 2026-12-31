# 58. Power design, second board, battery alarm, component list (31 Dec 2026)

Why: the user's build review listed: no power design for Jetson/LiDAR, one ESP32 only covers one leg, nothing watches the battery, component list out of date.

- docs/POWER_AND_WIRING.md: budget, power tree, fuses, wire, grounding, board plan. Main fuse 30 A -> 40 A (sim peaks 38 A), only valid with the 6.5 A firmware limit. Paper design, nothing built.
- firmware/lift_board/: skeleton + host test for 4 DC lift legs (not compiled for ESP32, gains placeholders, ROS plugin does not talk to it).
- scripts/battery_watch.py: opt-in alarm and optional shutdown command. The Teensy stages already existed and are unchanged.
- fw_config.h: opt-in MASQ_INA226_40A (current register overflowed above 32.7 A). Default unchanged; host tests 74/74 both ways.
- docs/component_list.csv: new. The reviewer's own component_list.csv is not in the repo or on this laptop, so this is a separate list; superseded rows kept and marked.
