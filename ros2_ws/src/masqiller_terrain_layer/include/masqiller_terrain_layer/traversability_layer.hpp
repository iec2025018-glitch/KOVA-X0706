// Nav2 costmap layer: traversability from an elevation-map cell cloud (masqiller roadmap C2).
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "masqiller_terrain_layer/traversability_cost.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace masqiller_terrain_layer
{

/// Subscribes to a PointCloud2 with one point per elevation-map cell (fields x, y, z, slope_deg, step_m,
/// rough_m, grad_x, grad_y; any frame) and writes a traversability cost into its own grid, which is
/// max-combined into the master costmap. Cells keep their last cost after they leave the elevation map
/// window (memory), and are overwritten whenever the map reports them again. The slope limit follows the
/// measured track width and lift (joint_states). The uphill term uses the grade along the line from the
/// robot to the cell (the direction a path from the robot crosses it), because a 2D costmap is isotropic.
class TraversabilityLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  TraversabilityLayer() = default;
  ~TraversabilityLayer() override = default;

  void onInitialize() override;
  void reset() override;
  bool isClearable() override {return true;}
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

private:
  void cellsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void jointCallback(const sensor_msgs::msg::JointState::ConstSharedPtr msg);
  template<typename T>
  T param(const std::string & name, const T & default_value);

  std::string cells_topic_;
  std::string joint_topic_;
  std::string width_joints_csv_;
  std::string lift_joints_csv_;
  std::vector<std::string> width_joints_;
  std::vector<std::string> lift_joints_;
  double uphill_min_dist_{0.3};
  double transform_tolerance_{0.3};
  bool footprint_clearing_{true};
  bool rolling_window_{false};
  double unseen_cost_{0.0};      // master cost for cells this layer has not seen (0 = off, see unseenCost)
  TraversabilityModel model_;

  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pending_;
  double width_offset_{0.0};
  double lift_{0.0};
  bool have_joints_{false};
  size_t msgs_{0};
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;

  nav2::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cells_sub_;
  nav2::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Logger logger_{rclcpp::get_logger("traversability_layer")};
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace masqiller_terrain_layer
