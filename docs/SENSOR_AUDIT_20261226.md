# Sensor audit, 26 Dec 2026: are the simulated readings true?

## Verdict

Every sensor's readings come from the simulated scene, not from fixed or random numbers. Two real errors were found and fixed. Some readings are **more perfect than real hardware**, and those must not be presented as realistic.

## How it was tested

A test room with walls and boxes of different colours at known, asymmetric positions, plus a 10 degree ramp. Each reading was compared with a value calculated independently from that geometry and the robot's true pose (`tests/masqiller_tests/sensor_audit/`: `truth.py`, `record.py`, `analyze.py`; raw output in `result_default.txt` and `result_noise.txt`). Readings were taken parked, spinning, driving and on the ramp.

## Results

| Sensor | What was compared | Result | Verdict |
|---|---|---|---|
| 3D LiDAR (`/lidar/points`) | each ray against the calculated distance | matched rays: mean error below 0.5 mm; noise 9.9 mm (set: 10), 19.8 mm with noise on (set: 20) | True, see limits 1-3 |
| Depth image | every 4th pixel | 99.96-100 % within 1 cm; median error 1.3 mm | True |
| Depth point cloud | points against surfaces, in the labelled frame | **0.6 % before the fix**, 100 % after | Fixed |
| Colour camera | colour at the pixel where each object should appear | 99.9 % | True |
| Rear camera | same | 99.9 % | True |
| Camera field of view | image angles against the D435i | **was 87 x 71 (depth), 69 x 55 (colour)**; now 87 x 56.5 and 69 x 42.3 | Fixed |
| 8 ToF | published distance against the nearest point in the cone | cliff: within 0.1 mm; obstacle: within 4 mm, except flat floor seen at a shallow angle, 40 mm (2 %) short | True, see limit 3 |
| IMU accelerometer | gravity flat and on the ramp; speed gained while driving | exact on `/imu/data`; A/B/C differ by exactly their declared offsets; 0.30 m/s against 0.30 | True |
| IMU gyroscope | integrated spin against true heading | within 0.2 degrees in 195 | True |
| IMU A/B/C noise and offsets | measured against the values written in the model | match | As declared |
| Wheel odometry (`/odom`) | distance and heading against true pose | +0.5 % distance, 0.8 degrees in 195; computed from joint readings | True |
| Rates | message time stamps | LiDAR 10, cameras 30 / 15, ToF 30, IMU 100 / 200, joints and odometry 100 Hz | As configured |

## The two errors fixed

1. **Depth point cloud was rotated.** Gazebo labelled it with the camera's optical frame, but its points use the x-forward camera frame, so anything using the cloud saw the world in the wrong place. Fixed in `spawn_masqiller.launch.py`: the cloud now has its own bridge that labels it `camera_link`.
2. **Camera views were too tall.** 4:3 images with 16:9 horizontal angles. Depth is now 848 x 480 and colour 640 x 360 (both real D435i stream modes). The depth noise constant, which depends on image width, was updated. Intel lists [87 x 58 for depth](https://www.intel.com/content/www/us/en/products/sku/190004/intel-realsense-depth-camera-d435i/specifications.html) and about [69.4 x 42.5 for colour](https://www.intel.co.uk/content/www/uk/en/support/articles/000030385/emerging-technologies/intel-realsense-technology.html). Camera results recorded before 26 Dec used the taller view.

## More perfect than real hardware (state these in the submission)

- **IMU orientation is the simulator's true attitude** (error 0.000-0.006 degrees), even with noise on. A bare IMU chip does not measure orientation. Use the filtered estimate (`imu_complementary.py`, `/imu/data_filtered`), never the orientation in `/imu/data`, for any claim about levelling or localisation.
- **By default** the depth image, ToF, cameras and `/imu/data` have no noise. Only the LiDAR (10 mm) and IMU A/B/C are noisy. For results meant to be realistic, launch with `sensor_noise:=datasheet`.
- Joint encoders are exact: no tick quantisation or noise.
- Noise values come from datasheets, not from measurements of real parts (the robot is not built).

## Limits

1. **57 % of LiDAR points hit the robot itself**, and another 3 % are lost inside its 5 cm minimum range. This follows from the upside-down mount above the body. Anything using the cloud must crop out the robot.
2. The LiDAR is a regular 32 x 360 grid (about 115 000 points/s). The [real L2](https://www.unitree.com/L2) lists 64 000 and a non-repeating pattern. Motion distortion is not modelled.
3. At object edges and shallow angles the renderer is less accurate: about 5-6 % of LiDAR rays are off by a median of 3 cm (worst 1.4 m, at edges), and ToF reads about 2 % short.
4. The rear camera is 112 x 96 degrees; the real 160 degree lens is wider and distorted.

## Not tested

Cliff sensors over a real drop (only floor and ramp distances), the delay values on the `/delayed` topics, the optional 2D LiDAR (off by default), and how realistic the images look.
