# final_staged/fixes (25 Dec 06:56, test lead)
Fixes for risk tests F2 (stale sensors, change_reasons/23), G3 (pack cut on every actuator, 24), F1 warning + mapper
shutdown traceback (25). Install with `./install.sh` (--check / --rollback), AFTER grassfix v9 + codefix: the mapper
is built on grassfix/staged_v9/elevation_mapper.py (49114cf4) and install.sh refuses any other live base.
motor_model.py is not changed. Staged file md5s: STAGED.md5. Unit tests (on an overlay of live + v9 + these):
test_map_freshness 8/8 (map_stale_s 1.0), test_pack_cut 5/5, navigation 10/10, reconfig 50/50 + test_reconfig_core ALL OK, description 7/7.
NOT here, NOT to install: ../reconfig_core_rocks_sigma.py (rocks margin, see ../ROCKS_MARGIN_NOTE.md).
