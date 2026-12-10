// masqiller sensor board OUTLINE (ESP32 + micro_ros_arduino / micro_ros_platformio). NOT TESTED ON HARDWARE.
// 8 x VL53L1X (Pololu VL53L1X library) -> /tof/{fl,fr,bl,br}_{obstacle,cliff}, sensor_msgs/LaserScan.
// Optional IMU on the same board (ENABLE_IMU) -> /imu/data, sensor_msgs/Imu in imu_link (bringup imu_driver:=esp32).
//
// ROS message mapping (identical to the simulation, see masqiller_bringup/docs/SENSOR_MOUNTS.md):
//   header.frame_id  tof_<corner>_<role>_link (x = beam axis, from the URDF)
//   header.stamp     rmw_uros_epoch_nanos() after rmw_uros_sync_session() (host time)
//   angle_min/max    -0.2356 / +0.2356 rad, angle_increment 0.1178 rad -> 5 ranges, like the sim (ros_gz_bridge
//                    publishes the middle row of the 5x5 gz grid)
//   ranges[0..4]     the ONE VL53L1X distance [m] copied into all 5 (the sensor returns one value for its
//                    27 deg cone). REP-117: +inf = no target (status 2/4/7 "signal fail / out of bounds"),
//                    NaN = error (sigma fail / wrap-around), -inf = below range_min.
//   intensities[0..4] signal rate [MCPS] (quality hint for filters)
//   range_min/max    0.04 m / 4.0 m (sim); real long mode ~3.6 m dark, ~1.3 m short mode / sunlight
//   scan_time        timing budget (e.g. 0.033 s); time_increment 0
// Modes: obstacle sensors LONG mode, 33 ms budget (30 Hz, as the sim); cliff sensors SHORT mode, 20 ms budget.
// ROI: full 16x16 SPADs = 27 deg (sim). See SENSOR_MOUNTS.md for why the obstacle sensors may need ROI 8x8.
//
// Wiring: one I2C bus (400 kHz), XSHUT of each sensor on its own GPIO; at boot hold all in reset, then release
// one at a time and give it a new address 0x30..0x37. Cable length to the corner pods ~0.5 m: use twisted
// SDA/SCL+GND pairs or an I2C buffer (PCA9615) if the bus errors.
//
// Transport: micro-ROS serial at 921600 (agent: masqiller_bringup tof_microros.launch.py). Bandwidth:
// 8 x 30 Hz x ~120 B = ~29 kB/s, fine for 921600 baud. Use best-effort publishers.
#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/imu.h>
#include <math.h>

struct Tof { const char *topic, *frame; uint8_t xshut, addr; bool longmode; VL53L1X dev; rcl_publisher_t pub;
             sensor_msgs__msg__LaserScan msg; float ranges[5], intens[5]; };
Tof tof[8] = {
  {"/tof/fl_obstacle", "tof_fl_obstacle_link", 13, 0x30, true}, {"/tof/fl_cliff", "tof_fl_cliff_link", 14, 0x31, false},
  {"/tof/fr_obstacle", "tof_fr_obstacle_link", 25, 0x32, true}, {"/tof/fr_cliff", "tof_fr_cliff_link", 26, 0x33, false},
  {"/tof/bl_obstacle", "tof_bl_obstacle_link", 27, 0x34, true}, {"/tof/bl_cliff", "tof_bl_cliff_link", 32, 0x35, false},
  {"/tof/br_obstacle", "tof_br_obstacle_link", 33, 0x36, true}, {"/tof/br_cliff", "tof_br_cliff_link", 4, 0x37, false},
};

rcl_node_t node; rclc_support_t support; rcl_allocator_t allocator;

void setup_tof() {
  for (auto &t : tof) { pinMode(t.xshut, OUTPUT); digitalWrite(t.xshut, LOW); }
  delay(10);
  for (auto &t : tof) {
    digitalWrite(t.xshut, HIGH); delay(5);
    t.dev.setTimeout(100);
    if (!t.dev.init()) continue;                 // report via a diagnostics topic in the real firmware
    t.dev.setAddress(t.addr);
    t.dev.setDistanceMode(t.longmode ? VL53L1X::Long : VL53L1X::Short);
    t.dev.setMeasurementTimingBudget(t.longmode ? 33000 : 20000);
    // t.dev.setROISize(8, 8);                   // ~20 deg FoV, see SENSOR_MOUNTS.md (obstacle sensors)
    t.dev.startContinuous(t.longmode ? 33 : 25);
  }
}

void setup() {
  Serial.begin(921600);
  set_microros_transports();
  Wire.begin(21, 22, 400000);
  setup_tof();
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "tof_board", "", &support);
  rmw_uros_sync_session(1000);
  for (auto &t : tof) {
    rclc_publisher_init_best_effort(&t.pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), t.topic);
    t.msg.header.frame_id.data = (char *)t.frame;
    t.msg.header.frame_id.size = strlen(t.frame); t.msg.header.frame_id.capacity = t.msg.header.frame_id.size + 1;
    t.msg.angle_min = -0.2356f; t.msg.angle_max = 0.2356f; t.msg.angle_increment = 0.1178f;
    t.msg.range_min = 0.04f; t.msg.range_max = 4.0f;
    t.msg.scan_time = t.longmode ? 0.033f : 0.020f;
    t.msg.ranges.data = t.ranges; t.msg.ranges.size = t.msg.ranges.capacity = 5;
    t.msg.intensities.data = t.intens; t.msg.intensities.size = t.msg.intensities.capacity = 5;
  }
}

void loop() {
  for (auto &t : tof) {
    if (!t.dev.dataReady()) continue;
    t.dev.read(false);
    float r;
    switch (t.dev.ranging_data.range_status) {
      case VL53L1X::RangeValid: r = t.dev.ranging_data.range_mm * 1e-3f; break;
      case VL53L1X::SignalFail: case VL53L1X::OutOfBoundsFail: r = INFINITY; break;   // nothing there (cliff!)
      default: r = NAN; break;                                                         // unreliable
    }
    if (r < 0.04f) r = -INFINITY;
    int64_t ns = rmw_uros_epoch_nanos();
    t.msg.header.stamp.sec = ns / 1000000000LL; t.msg.header.stamp.nanosec = ns % 1000000000LL;
    for (int i = 0; i < 5; i++) { t.ranges[i] = r; t.intens[i] = t.dev.ranging_data.peak_signal_count_rate_MCPS; }
    rcl_publish(&t.pub, &t.msg, NULL);
  }
  // ENABLE_IMU: read the IMU at 100 Hz, fill sensor_msgs/Imu (frame imu_link, orientation from the chip's fusion,
  // covariances from the Allan-variance run), publish on /imu/data.
}
