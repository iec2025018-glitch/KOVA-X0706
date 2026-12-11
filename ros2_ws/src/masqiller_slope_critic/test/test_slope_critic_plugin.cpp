// Integration test (no sim): load mppi::critics::MasqillerSlopeCritic through pluginlib exactly as the MPPI
// CriticManager does, configure it on a lifecycle node with the overlay's parameters, publish an elevation cell
// cloud (3 deg plane rising towards +x, frame odom) and score straight trajectories.
// Needs the install space sourced (pluginlib) and its own ROS domain, e.g.
//   ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ./test_slope_critic_plugin
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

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
  const int n = 81;
  mod.resize(n * n);
  sensor_msgs::PointCloud2Iterator<float> ix(m, "x"), iy(m, "y"), igx(m, "grad_x"), igy(m, "grad_y");
  const float g = static_cast<float>(std::tan(grade_deg * M_PI / 180.0));
  for (int r = 0; r < n; ++r) {
    for (int c = 0; c < n; ++c, ++ix, ++iy, ++igx, ++igy) {
      *ix = -2.0f + 0.05f * c;
      *iy = -2.0f + 0.05f * r;
      *igx = g;
      *igy = 0.0f;
    }
  }
  return m;
}
}  // namespace

TEST(Plugin, LoadsConfiguresAndScores)
{
  const std::string ns = "FollowPath.MasqillerSlopeCritic";
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
    {ns + ".cost_weight", 20.0}, {ns + ".forbidden_cost", 10000.0},
    {ns + ".uphill_speed_mps", std::vector<double>{0.0, 0.1, 0.3}},
    {ns + ".uphill_max_deg", std::vector<double>{2.9, 2.6, 2.0}},
    {ns + ".downhill_max_deg", 12.0}, {ns + ".cells_topic", std::string("/test_slope/cells")}});
  auto parent = std::make_shared<nav2::LifecycleNode>("controller_server", "", opts);
  std::string pname = "FollowPath";
  mppi::ParametersHandler handler(parent, pname);

  // Costmap2DROS builds its own NodeOptions (parameter_overrides are dropped): pass them as ROS arguments
  rclcpp::NodeOptions copts;
  copts.arguments({"--ros-args", "-p", "global_frame:=odom", "-p", "robot_base_frame:=base_link", "-p",
      "rolling_window:=true", "-p", "plugins:=[inflation_layer]", "-p",
      "inflation_layer.plugin:=nav2_costmap_2d::InflationLayer"});
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap", "/", false, copts);
  costmap->configure();
  ASSERT_EQ(costmap->getGlobalFrameID(), "odom");

  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader("nav2_mppi_controller",
    "mppi::critics::CriticFunction");
  // CriticManager::getFullName() prefixes "mppi::critics::"
  std::unique_ptr<mppi::critics::CriticFunction> critic(
    loader.createUnmanagedInstance("mppi::critics::MasqillerSlopeCritic"));
  ASSERT_TRUE(critic);
  critic->on_configure(parent, pname, ns, costmap, &handler);
  handler.start();
  EXPECT_EQ(critic->getName(), ns);

  auto pubnode = rclcpp::Node::make_shared("cells_pub");
  auto pub = pubnode->create_publisher<sensor_msgs::msg::PointCloud2>("/test_slope/cells",
      rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(parent->get_node_base_interface());
  ex.add_node(pubnode);

  // trajectories: up the slope at 0.3 m/s, across it, down it
  const int T = 30;
  mppi::models::Trajectories traj;
  traj.reset(3, T);
  for (int t = 0; t < T; ++t) {
    traj.x(0, t) = 0.03f * (t + 1);
    traj.y(1, t) = 0.03f * (t + 1);
    traj.x(2, t) = -0.03f * (t + 1);
  }
  mppi::models::State state;
  state.reset(3, T);
  state.pose.pose.position.x = 0.0;
  state.pose.pose.position.y = 0.0;
  mppi::models::Path path;
  geometry_msgs::msg::Pose goal;
  Eigen::ArrayXf costs = Eigen::ArrayXf::Zero(3);
  float dt = 0.1f;
  mppi::CriticData data{state, traj, path, goal, costs, dt, false, nullptr, nullptr, std::nullopt, std::nullopt, {}};

  critic->score(data);    // no cells yet: no cost
  EXPECT_FLOAT_EQ(costs.sum(), 0.0f);

  bool scored = false;
  for (int i = 0; i < 100 && !scored; ++i) {
    pub->publish(planeCloud(3.0, parent->now()));
    ex.spin_some(std::chrono::milliseconds(50));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    costs.setZero();
    critic->score(data);
    scored = costs(0) > 0.0f;
  }
  ASSERT_TRUE(scored) << "no cell cloud received";
  EXPECT_NEAR(costs(0), 10020.0f, 1.0f);    // 3 deg head-on at 0.3 m/s: forbidden (limit 2.0)
  EXPECT_FLOAT_EQ(costs(1), 0.0f);          // across: lateral 3 deg
  EXPECT_FLOAT_EQ(costs(2), 0.0f);          // down 3 deg

  // stale map (> max_age 2 s): not scored
  ex.remove_node(pubnode);
  std::this_thread::sleep_for(std::chrono::milliseconds(2300));
  costs.setZero();
  critic->score(data);
  EXPECT_FLOAT_EQ(costs.sum(), 0.0f);
  critic.reset();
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
