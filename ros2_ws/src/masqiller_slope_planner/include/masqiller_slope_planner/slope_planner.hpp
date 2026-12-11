// Nav2 global planner masqiller_slope_planner::SlopeLatticePlanner (12 Dec 2026): direction-aware lattice search
// (lattice_planner.hpp) on the elevation-map gradients plus the Nav2 global costmap (lethal / inscribed cells block).
//
// Subscribes to the elevation_mapper cell cloud (/elevation_map/cells: x y ... grad_x grad_y, frame odom), transforms
// it into the costmap frame (yaw + translation, as the slope critic / terrain layer) and keeps every cell it has seen
// in a GradeMemory (the mapper only publishes an 8 x 8 m robot-centred window). Parameters: README in the
// overlay generator (~/swerve_metrics/masqiller_tests/planning/slope_limits/motor_slope_limits.py, *_planner).
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "masqiller_slope_planner/lattice_planner.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace masqiller_slope_planner
{

class SlopeLatticePlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent, std::string name, nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
    std::function<bool()> cancel_checker) override;

private:
  void cellsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  PlanResult planLeg(
    const CostView & cv, const GradeMemory & mem, const Pose2 & s, const Pose2 & g,
    const std::function<bool()> & cancel_checker);

  std::string name_, global_frame_, cells_topic_;
  rclcpp::Logger logger_{rclcpp::get_logger("SlopeLatticePlanner")};
  rclcpp::Clock::SharedPtr clock_;
  nav2::TransformBuffer::SharedPtr tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  LatticePlanner planner_;
  double max_age_{5.0};
  double fill_radius_{0.0}, fill_min_share_{0.05}, attitude_fill_radius_{0.0}, attitude_max_deg_{30.0};

  std::mutex mutex_;
  GradeMemory memory_;
  rclcpp::Time cells_stamp_{0, 0, RCL_ROS_TIME};
  std::size_t msgs_{0};
  nav2::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  // attitude fill: body roll / pitch from the IMU (the EKF runs two_d_mode, so the start pose is flat)
  std::string imu_topic_;
  nav2::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  double imu_roll_{0.0}, imu_pitch_{0.0};
  rclcpp::Time imu_stamp_{0, 0, RCL_ROS_TIME};
  bool have_imu_{false};

  // hysteresis: the previous plan's (densified) points for the same goal
  std::vector<std::pair<double, double>> prev_path_;
  double prev_gx_{1e30}, prev_gy_{1e30};
};

}  // namespace masqiller_slope_planner
