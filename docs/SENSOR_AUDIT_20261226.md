# Sensor audit, 26 Dec 2026: are the simulated readings true?

## Verdict

Final re-test output: `result_final.txt`. (1 Jan: the depth 99.96–100 %, ToF 0.1 mm and "IMU exact" figures below come from the noise-off run `result_default.txt`; with noise on, `result_final.txt` shows 78–86 % depth match.) Every sensor's readings come from the simulated scene, not from fixed or random numbers. Two real errors were found and fixed. Some readings are still more perfect than real hardware by default, and must not be presented as realistic.

## How it was tested

A test room with walls and boxes of different colours at known, asymmetric positions, plus a 10 degree ramp. Each reading was compared with a value calculated independently from that geometry and the robot's true pose (`tests/masqiller_tests/sensor_audit/`: `truth.py`, `record.py`, `analyze.py`; raw output in `result_default.txt` and `result_noise.txt`). Readings were taken parked, spinning, driving and on the ramp.

## Results

| Sensor | What was compared | Result | Verdict |
|---|---|---|---|
| 3D LiDAR (`/lidar/points`) | each ray against the calculated distance | matched rays: mean error below 0.5 mm; noise 9.9 mm (set: 10), 19.7 mm with noise on (set: 20) | True, see limits 1-3 |
| Depth image | every 4th pixel | 99.96-100 % within 1 cm; median error 1.3 mm | True |
| Depth point cloud | points against surfaces, in the labelled frame | **0.6 % before the fix**, 100 % after | Fixed |
| Colour camera | colour at the pixel where each object should appear | 99.9 % | True |
| Rear camera | same | 99.9 % | True |
| Camera field of view | image angles against the D435i | **was 87 x 71 (depth), 69 x 55 (colour)**; now 87 x 56.5 and 69 x 42.3 | Fixed |
| 8 ToF | published distance against the nearest point in the cone | cliff: within 0.1 mm; obstacle: within 4 mm, except flat floor seen at a shallow angle, 40 mm (2 %) short | True, see limit 3 |
| IMU accelerometer | gravity flat and on the ramp; speed gained while driving | exact on `/imu/data`; A/B/C differ by exactly their declared offsets; ~~0.30 m/s against 0.30~~ **0.29 m/s against 0.30 with the body pitch removed** (corrected 1 Jan: was "0.30 against 0.30"; the saved outputs said 0.365, because the check did not remove gravity leaking into the x axis as the rover pitches up to 1.3°; `result_imu_speed.txt`) | True |
| IMU gyroscope | integrated spin against true heading | within 0.2 degrees in 195 | True |
| IMU A/B/C noise and offsets | measured against the values written in the model | match | As declared |
| Wheel odometry (`/odom`) | distance and heading against true pose | +0.5 % distance, 0.8 degrees in 195; computed from joint readings | True |
| Rates | message time stamps | LiDAR 10 (now 5.5), cameras 30 / 15, ToF 30, IMU 100 / 200, joints and odometry 100 Hz | As configured |

## The two errors fixed

1. **Depth point cloud was rotated.** Gazebo labelled it with the camera's optical frame, but its points use the x-forward camera frame, so anything using the cloud saw the world in the wrong place. Fixed in `spawn_masqiller.launch.py`: the cloud now has its own bridge that labels it `camera_link`.
2. **Camera views were too tall.** 4:3 images with 16:9 horizontal angles. Depth is now 848 x 480 and colour 640 x 360 (both real D435i stream modes). The depth noise constant, which depends on image width, was updated. Intel lists [87 x 58 for depth](https://www.intel.com/content/www/us/en/products/sku/190004/intel-realsense-depth-camera-d435i/specifications.html) and about [69.4 x 42.5 for colour](https://www.intel.co.uk/content/www/uk/en/support/articles/000030385/emerging-technologies/intel-realsense-technology.html). Camera results recorded before 26 Dec used the taller view.

## Realistic sensor options (second pass, same night)

| Item | Now | Switch |
|---|---|---|
| `/imu/data` orientation is the simulator's true attitude (still the default) | option: estimated from the noisy gyro and accelerometer: within 0.36-0.57 degrees of true tilt; heading is relative (no compass) | turn on with `imu_orientation:=estimated` |
| IMU A/B/C published an orientation a BMI088 cannot measure | none published | (model) |
| Sensor noise is off by default | option: datasheet noise | turn on with `sensor_noise:=datasheet` |
| LiDAR gave about 115 000 points/s | 5.55 Hz as the L2, about 64 000 points/s | (model) |

**Navigation is not yet robust to the realistic settings (tested 26-27 Dec).** With noise and estimated orientation on, none of three long drives got out and back. On the reconfiguration course either setting alone was enough to fail; with both off it passed. ~~The 80 mm ditch skill was unaffected (3/3).~~ **[Corrected 1 Jan: that test dropped the lidar and depth camera and started no mapper, so the policy got an all-zero terrain scan (`no_scan`) in both settings; it says nothing about robustness to sensor noise. Rerun with a height map: change 64.]** **[1 Jan rerun with a height map (change 64): 80 mm crossed 3 of 3 by both policies, with or without the map; 150 mm 0 of 3 for both, with "succeeded" falsely reported. The ditch skill does not transfer to Gazebo at 150 mm.]** Both settings are therefore off by default: results are with ideal IMU attitude and, except LiDAR and IMU A/B/C, noise-free sensors.

*1 Jan: each setting was tried once, on a machine at load 12–19, so "either setting alone was enough to fail" is weak evidence (n = 1). The drives also use the simulator's true position.*

## Still idealised or worth knowing

- Joint encoders are exact: no tick quantisation or noise.
- Noise values come from datasheets, not from measurements (the robot is not built).
- With noise on, `/imu/data` acceleration carries an uncalibrated offset, drawn anew at each launch (1.24 m/s2 in the re-test). The attitude filter is given the calibration; anything reading raw acceleration is not. Set `MASQ_SENSOR_NOISE_SEED` for repeatable runs.
- With `timing:=` on, `/imu/data` keeps the old true orientation.

## Limits

1. **57 % of LiDAR points hit the robot itself**, as a real L2 mounted this way would. The navigation nodes already crop them (`self_filter_box`), and every self-hit measured falls inside that box. Other consumers of the raw cloud must crop too.
2. The LiDAR scans a regular 32 x 360 grid; the real L2 pattern does not repeat. Motion distortion is not modelled.
3. At object edges and shallow angles the renderer is less accurate: about 5-6 % of LiDAR rays are off by a median of 3 cm (worst 1.4 m, at edges; rechecked 1 Jan, `result_unmatched.txt`), and ToF reads about 2 % short.
4. The rear camera is 112 x 96 degrees; the real 160 degree lens is wider and distorted.

## Not tested

Cliff sensors over a real drop (only floor and ramp distances), the delay values on the `/delayed` topics, the optional 2D LiDAR (off by default), and how realistic the images look.
