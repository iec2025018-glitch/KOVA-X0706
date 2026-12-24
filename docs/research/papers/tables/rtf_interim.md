# Gazebo + ROS 2 real-time factor, reconf demo world (single runs, loaded machine)

| run | change | rtf | cpu_s_per_sim_s | gz | python |
|---|---|---|---|---|---|
| b1_base | baseline | 0.147 | 24.2 | 4.5 | 18.7 |
| b1_fast | EventsExecutor (all rclpy nodes) | 0.24 | 13.1 | 4.3 | 7.8 |
| b1_both | + /clock throttled to 200 Hz | 0.292 | 8.7 | 3.7 | 4.3 |

- Copied from masqiller_tests/results/rtf_interim.md (24 Dec). One run each on a machine loaded by other agents: no variance estimate yet; behavioural equivalence (same trajectory) not yet validated.
