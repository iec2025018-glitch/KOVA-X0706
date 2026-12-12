// MPPI critic: direction-aware slope limits from the elevation map (masqiller, slope2, 11 Dec 2026).
//
// Subscribes to the elevation_mapper cell cloud (/elevation_map/cells: x y z variance slope_deg step_m rough_m
// grad_x grad_y, frame odom), keeps the latest gradient grid (transformed into the costmap frame) and scores every
// sampled trajectory with masqiller_slope_critic::scoreTrajectories(): along-track uphill against the speed-
// dependent motor limit, downhill against the braking limit, lateral against the side-grip limit. Segments over
// a forbidden grade add forbidden_cost (x share of segments), the free..max band adds up to cost_weight.
//
// The class lives in mppi::critics because the MPPI CriticManager prefixes every name in `critics` with
// "mppi::critics::" before asking pluginlib.
//
// Opt-in stall memory (stall_memory: true, 12 Dec 2026, stall_memory.hpp): commanded translations (stall_cmd_topic)
// that keep their direction while the robot does not move are recorded and trajectories heading that way from there
// get stall_cost. Default false: scoring identical to the slope-only critic.
#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "masqiller_slope_critic/slope_model.hpp"
#include "masqiller_slope_critic/stall_memory.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace mppi::critics
{

class MasqillerSlopeCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  void cellsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void cmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg);

  std::string cells_topic_;
  double resolution_{0.05};
  double max_age_{2.0};
  int step_{2};
  float weight_{20.0f};
  float forbidden_cost_{10000.0f};
  masqiller_slope_critic::SlopeLimits lim_;

  std::mutex mutex_;
  std::shared_ptr<const masqiller_slope_critic::GradeGrid> grid_;
  rclcpp::Time grid_stamp_{0, 0, RCL_ROS_TIME};
  std::size_t msgs_{0};
  rclcpp::Clock::SharedPtr clock_;
  nav2::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

  // stall memory (opt-in)
  bool stall_on_{false};
  double stall_cmd_max_age_{0.5};
  std::string stall_cmd_topic_;
  std::unique_ptr<masqiller_slope_critic::StallMemory> stall_;
  std::mutex cmd_mutex_;
  double cmd_vx_{0.0}, cmd_vy_{0.0};
  rclcpp::Time cmd_stamp_{0, 0, RCL_ROS_TIME};
  bool have_cmd_{false};
  nav2::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
};

}  // namespace mppi::critics
