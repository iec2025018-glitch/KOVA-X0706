# F2 sensor freeze: stale input is invisible to the stack (25 Dec 04:45, test lead; no live code changed)
Evidence: risk_suite/runs/F2_cam_freeze (SIGSTOP timing_relay t 50-80 s sim). The robot drove 5.5 m at 0.14-0.35 m/s on a
frozen map and a frozen IMU, then blocked for good at x 20.83 (passage 2 entry, clear_m 0.036).
Cause: masqiller_navigation/scripts/elevation_mapper.py:177 `create_timer(1/pub_rate, self.publish)` with :814
`stamp = self.get_clock().now()`: the map is re-sent with a fresh stamp even when no depth/cloud has been integrated.
masqiller_reconfig/scripts/reconfig_policy.py:233 sets t_cells = now on receipt; :329 fresh = age < map_timeout_s (2 s).
Proposed fix, minimal and opt-in:
1. mapper: keep t_last_input (depth or cloud integrated); publish() skips (or stamps t_last_input) when
   now - t_last_input > input_timeout_s (default 1.0); add input_age_s to /elevation_map/stats; warn once (throttled).
2. policy: fresh = receipt age < map_timeout AND (now - msg.header.stamp) < map_timeout. The existing no_map path then
   applies; make no_map cap the speed at v_blind (0.08) or 0 (check mission_bt's no_map handling first).
3. stability_guard: IMU-age check (> 0.5 s -> margin unknown -> slow/stop).
Validate by rerunning F2 (queue_final.sh recipe): expected no_map within 1-2 s of t 50, v <= 0.08 while frozen, full recovery after t 80.
