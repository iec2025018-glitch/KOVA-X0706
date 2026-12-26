# 42. Sensor audit: point cloud frame and camera field of view (26 Dec)

Why: the user asked for every sensor to be checked against truth before the final submission. Full results: `docs/SENSOR_AUDIT_20261226.md`.

| Change | Reason | Undo |
|---|---|---|
| `spawn_masqiller.launch.py`: `/camera/points` on its own bridge with `override_frame_id: camera_link` | points are x-forward, the gz label said optical; 0.6 % matched before, 100 % after | remove the `bridge_cloud` block |
| D435i depth 848x480, colour 640x360 (`masqiller_gazebo.xacro`, `tools/gen.py`, real-camera config) | vertical view was 71 / 55 deg, the D435i has 58 / 42.5 | set both back to 640x480 |
| `sensor_noise.yaml`: depth k 0.00474 -> 0.00358, native sigma 0.0107 -> 0.0081 | both follow from the focal length in pixels (337 -> 447) | restore the old values |

Backups: `tests/masqiller_tests/sensor_audit/*.pre`.
