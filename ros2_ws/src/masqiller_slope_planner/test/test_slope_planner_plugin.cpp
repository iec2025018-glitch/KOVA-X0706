// Integration test (no sim): load masqiller_slope_planner::SlopeLatticePlanner through pluginlib as planner_server
// does, configure it on a lifecycle node named planner_server with the REAL overlay file (parameter types as in the
// YAML), publish an elevation cell cloud (plane rising towards +x at 2.5 x the overlay's uphill limit, frame odom) and
// plan up the slope (switchbacks) and down it (direct).
// Needs the install space sourced (pluginlib) and its own ROS domain, e.g.
//   ROS_DOMAIN_ID=178 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ./test_slope_planner_plugin
// Env OVERLAY=<terrain_motor_*_planner.yaml> (default: the eta 0.297 planner overlay in the source config dir).
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/utils.hpp"

namespace
{
sensor_msgs::msg::PointCloud2 planeCloud(double grade_deg, const rclcpp::Time & stamp)
{
  sensor_msgs::msg::PointCloud2 m;
  m.header.frame_id = "odom";
  m.header.stamp = stamp;
  sensor_msgs::PointCloud2Modifier mod(m);
  mod.setPointCloud2Fields(
    4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "grad_x", 1, sensor_msgs::msg::PointField::FLOAT32, "grad_y", 1, sensor_msgs::msg::PointField::FLOAT32);
  const int n = 260;            // covers the whole 12 x 12 m costmap (unknown terrain is planned through)
  mod.resize(n * n);
  sensor_msgs::PointCloud2Iterator<float> ix(m, "x"), iy(m, "y"), igx(m, "grad_x"), igy(m, "grad_y");
  const float g = static_cast<float>(std::tan(grade_deg * M_PI / 180.0));
  for (int r = 0; r < n; ++r) {
    for (int c = 0; c < n; ++c, ++ix, ++iy, ++igx, ++igy) {
      *ix = -6.5f + 0.05f * (c + 0.5f);
      *iy = -6.5f + 0.05f * (r + 0.5f);
      *igx = g;
      *igy = 0.0f;
    }
  }
  return m;
}

geometry_msgs::msg::PoseStamped pose(double x, double y)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "odom";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

double maxUphillDeg(const nav_msgs::msg::Path & path, double grade_deg, double skip_start_m)
{
  const double g = std::tan(grade_deg * M_PI / 180.0);
  double up = -90.0;
  const auto & p0 = path.poses.front().pose.position;
  for (std::size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const auto & a = path.poses[i].pose.position;
    const auto & b = path.poses[i + 1].pose.position;
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    if (len < 1e-6 || std::hypot(a.x - p0.x, a.y - p0.y) < skip_start_m) {
      continue;
    }
    up = std::max(up, std::atan(g * (b.x - a.x) / len) * 180.0 / M_PI);
  }
  return up;
}
}  // namespace

TEST(Plugin, LoadsConfiguresAndPlansSwitchbacks)
{
  const char * env = std::getenv("OVERLAY");
  const std::string overlay = env ? env : std::string(std::getenv("HOME")) +
    "/ros2_ws/src/masqiller_navigation/config/terrain_motor_jgb37_520_12v_330rpm_planner.yaml";
  rclcpp::NodeOptions opts;
  opts.arguments({"--ros-args", "--params-file", overlay, "-p", "GridBased.cells_topic:=/test_slope_planner/cells"});
  auto parent = std::make_shared<nav2::LifecycleNode>("planner_server", "", opts);
  rclcpp::NodeOptions copts;
  copts.arguments({"--ros-args", "-p", "global_frame:=odom", "-p", "robot_base_frame:=base_link", "-p",
      "rolling_window:=false", "-p", "width:=12", "-p", "height:=12", "-p", "origin_x:=-6.0", "-p",
      "origin_y:=-6.0", "-p", "resolution:=0.05", "-p", "plugins:=[inflation_layer]", "-p",
      "inflation_layer.plugin:=nav2_costmap_2d::InflationLayer"});
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap", "/", false, copts);
  costmap->configure();

  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  std::shared_ptr<nav2_core::GlobalPlanner> planner =
    loader.createSharedInstance("masqiller_slope_planner::SlopeLatticePlanner");
  ASSERT_TRUE(planner);
  planner->configure(parent, "GridBased", costmap->getTfBuffer(), costmap);
  planner->activate();
  // planner_server declares <id>.plugin itself; the overlay must name this class
  parent->declare_parameter("GridBased.plugin", std::string(""));
  std::string plugin;
  ASSERT_TRUE(parent->get_parameter("GridBased.plugin", plugin));
  EXPECT_EQ(plugin, "masqiller_slope_planner::SlopeLatticePlanner");
  double up_max = 0.0;
  ASSERT_TRUE(parent->get_parameter("GridBased.uphill_max_deg", up_max));
  const double grade = std::min(2.5 * up_max, 15.0);

  auto never = []() {return false;};
  // no cells yet: unknown terrain, straight
  auto p0 = planner->createPlan(pose(-4.0, 0.0), pose(4.0, 0.0), {}, never);
  ASSERT_GT(p0.poses.size(), 10u);
  EXPECT_EQ(p0.header.frame_id, "odom");

  auto pubnode = rclcpp::Node::make_shared("cells_pub");
  auto pub = pubnode->create_publisher<sensor_msgs::msg::PointCloud2>("/test_slope_planner/cells",
      rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(parent->get_node_base_interface());
  ex.add_node(pubnode);
  nav_msgs::msg::Path p1;
  bool switchback = false;
  for (int i = 0; i < 60 && !switchback; ++i) {
    pub->publish(planeCloud(grade, parent->now()));
    ex.spin_some(std::chrono::milliseconds(50));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    p1 = planner->createPlan(pose(-4.0, 0.0), pose(4.0, 0.0), {}, never);
    double len = 0.0;
    for (std::size_t k = 0; k + 1 < p1.poses.size(); ++k) {
      len += std::hypot(p1.poses[k + 1].pose.position.x - p1.poses[k].pose.position.x,
          p1.poses[k + 1].pose.position.y - p1.poses[k].pose.position.y);
    }
    switchback = len > 1.5 * 8.0;
  }
  ASSERT_TRUE(switchback) << "no cell cloud received / no switchback";
  const double up = maxUphillDeg(p1, grade, 0.4);
  std::printf("plugin: %.1f deg plane, %zu poses, max along-track uphill %.2f deg (limit %.1f)\n", grade,
    p1.poses.size(), up, up_max);
  EXPECT_LE(up, up_max + 0.05);
  const auto & last = p1.poses.back().pose;
  EXPECT_NEAR(last.position.x, 4.0, 1e-6);
  EXPECT_NEAR(last.position.y, 0.0, 1e-6);

  // down the same slope: direct
  auto p2 = planner->createPlan(pose(4.0, 0.0), pose(-4.0, 0.0), {}, never);
  EXPECT_LT(p2.poses.size(), 8.0 / 0.05 * 1.3);

  // goal outside the costmap -> GoalOutsideMapBounds
  EXPECT_THROW(planner->createPlan(pose(-4.0, 0.0), pose(40.0, 0.0), {}, never), nav2_core::GoalOutsideMapBounds);
  planner->deactivate();
  planner->cleanup();
  planner.reset();
  costmap->cleanup();
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
