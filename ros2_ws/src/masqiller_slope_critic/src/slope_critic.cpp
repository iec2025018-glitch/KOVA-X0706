#include "masqiller_slope_critic/slope_critic.hpp"

#include <cmath>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"

namespace mppi::critics
{

void MasqillerSlopeCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(weight_, "cost_weight", 20.0f);
  getParam(forbidden_cost_, "forbidden_cost", 10000.0f);
  getParam(step_, "trajectory_point_step", 2);
  getParam(cells_topic_, "cells_topic", std::string("/elevation_map/cells"), ParameterType::Static);
  getParam(resolution_, "resolution", 0.05, ParameterType::Static);
  getParam(max_age_, "max_age", 2.0);
  getParam(lim_.min_speed, "min_speed", 0.03);
  getParam(lim_.score_slow, "score_slow_segments", true);
  getParam(lim_.slow_min_dist, "slow_min_dist", 0.001);
  getParam(lim_.uphill_speed, "uphill_speed_mps", std::vector<double>{0.0, 0.1, 0.3}, ParameterType::Static);
  getParam(lim_.uphill_max_deg, "uphill_max_deg", std::vector<double>{2.9, 2.6, 2.0}, ParameterType::Static);
  getParam(lim_.uphill_soft_fraction, "uphill_soft_fraction", 0.5);
  getParam(lim_.downhill_free_deg, "downhill_free_deg", 7.6);
  getParam(lim_.downhill_max_deg, "downhill_max_deg", 12.0);
  getParam(lim_.lateral_free_deg, "lateral_free_deg", 15.0);
  getParam(lim_.lateral_max_deg, "lateral_max_deg", 20.0);
  if (lim_.uphill_speed.size() != lim_.uphill_max_deg.size() || lim_.uphill_speed.empty()) {
    RCLCPP_ERROR(logger_, "%s: uphill_speed_mps and uphill_max_deg differ in length; using the defaults",
      name_.c_str());
    lim_.uphill_speed = {0.0, 0.1, 0.3};
    lim_.uphill_max_deg = {2.9, 2.6, 2.0};
  }
  auto node = parent_.lock();
  clock_ = node->get_clock();
  sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    cells_topic_, std::bind(&MasqillerSlopeCritic::cellsCallback, this, std::placeholders::_1),
    nav2::qos::SensorDataQoS());
  std::string up;
  for (std::size_t i = 0; i < lim_.uphill_speed.size(); ++i) {
    up += (i ? ", " : "") + std::to_string(lim_.uphill_max_deg[i]).substr(0, 4) + "@" +
      std::to_string(lim_.uphill_speed[i]).substr(0, 4);
  }
  RCLCPP_INFO(
    logger_, "%s: cells '%s'; uphill max %s deg@m/s (soft from %.0f%%), downhill %.1f/%.1f, lateral %.1f/%.1f deg; "
    "weight %.1f, forbidden %.0f; segments < %.3f m/s %s", name_.c_str(), cells_topic_.c_str(), up.c_str(),
    100.0 * lim_.uphill_soft_fraction, lim_.downhill_free_deg, lim_.downhill_max_deg, lim_.lateral_free_deg,
    lim_.lateral_max_deg, weight_, forbidden_cost_, lim_.min_speed,
    lim_.score_slow ? "scored against the hold limit" : "not scored (score_slow_segments false)");

  // opt-in stall memory (stall_memory.hpp; MOTOR_AWARE_NAV_12DEC.md)
  getParam(stall_on_, "stall_memory", false, ParameterType::Static);
  if (stall_on_) {
    masqiller_slope_critic::StallParams sp;
    double cost = sp.cost;
    getParam(stall_cmd_topic_, "stall_cmd_topic", std::string("/cmd_vel_nav"), ParameterType::Static);
    getParam(stall_cmd_max_age_, "stall_cmd_max_age", 0.5, ParameterType::Static);
    getParam(sp.min_cmd, "stall_min_cmd", sp.min_cmd, ParameterType::Static);
    getParam(sp.stall_time, "stall_time", sp.stall_time, ParameterType::Static);
    getParam(sp.max_move, "stall_max_move", sp.max_move, ParameterType::Static);
    getParam(sp.move_fraction, "stall_move_fraction", sp.move_fraction, ParameterType::Static);
    getParam(sp.cone_deg, "stall_cone_deg", sp.cone_deg, ParameterType::Static);
    getParam(sp.radius, "stall_radius", sp.radius, ParameterType::Static);
    getParam(sp.forget_dist, "stall_forget_dist", sp.forget_dist, ParameterType::Static);
    getParam(sp.ttl, "stall_ttl", sp.ttl, ParameterType::Static);
    getParam(sp.horizon, "stall_horizon", sp.horizon, ParameterType::Static);
    getParam(sp.min_disp, "stall_min_disp", sp.min_disp, ParameterType::Static);
    getParam(cost, "stall_cost", cost, ParameterType::Static);
    sp.cost = static_cast<float>(cost);
    stall_ = std::make_unique<masqiller_slope_critic::StallMemory>(sp);
    cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      stall_cmd_topic_, std::bind(&MasqillerSlopeCritic::cmdCallback, this, std::placeholders::_1),
      nav2::qos::StandardTopicQoS());
    RCLCPP_INFO(
      logger_, "%s: stall memory on: command '%s', stall after %.1f s within %.2f m at >= %.2f m/s, cone %.0f deg, "
      "radius %.2f m, forget %.1f m / %.0f s, horizon %.1f s, cost %.0f", name_.c_str(), stall_cmd_topic_.c_str(),
      sp.stall_time, sp.max_move, sp.min_cmd, sp.cone_deg, sp.radius, sp.forget_dist, sp.ttl, sp.horizon, cost);
  }
}

void MasqillerSlopeCritic::cmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  cmd_vx_ = msg->linear.x;
  cmd_vy_ = msg->linear.y;
  cmd_stamp_ = clock_->now();
  have_cmd_ = true;
}

void MasqillerSlopeCritic::cellsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const std::size_t n = static_cast<std::size_t>(msg->width) * msg->height;
  bool have[4] = {false, false, false, false};
  for (const auto & f : msg->fields) {
    have[0] |= f.name == "x";
    have[1] |= f.name == "y";
    have[2] |= f.name == "grad_x";
    have[3] |= f.name == "grad_y";
  }
  if (!(have[0] && have[1] && have[2] && have[3])) {
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 5000, "%s: cell cloud needs x, y, grad_x, grad_y", name_.c_str());
    return;
  }
  // cloud frame -> costmap global frame (gravity-aligned frames: yaw + translation, as the terrain layer)
  double c = 1.0, s = 0.0, tx = 0.0, ty = 0.0;
  const std::string gframe = costmap_ros_->getGlobalFrameID();
  if (!msg->header.frame_id.empty() && msg->header.frame_id != gframe) {
    try {
      const auto ts = costmap_ros_->getTfBuffer()->lookupTransform(
        gframe, msg->header.frame_id, tf2::TimePointZero);
      const auto & q = ts.transform.rotation;
      double r, p, yaw;
      tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(r, p, yaw);
      c = std::cos(yaw);
      s = std::sin(yaw);
      tx = ts.transform.translation.x;
      ty = ts.transform.translation.y;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: %s", name_.c_str(), e.what());
      return;
    }
  }
  std::vector<float> xs, ys, gxs, gys;
  xs.reserve(n);
  ys.reserve(n);
  gxs.reserve(n);
  gys.reserve(n);
  sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), igx(*msg, "grad_x"),
  igy(*msg, "grad_y");
  for (; ix != ix.end(); ++ix, ++iy, ++igx, ++igy) {
    xs.push_back(static_cast<float>(c * *ix - s * *iy + tx));
    ys.push_back(static_cast<float>(s * *ix + c * *iy + ty));
    gxs.push_back(static_cast<float>(c * *igx - s * *igy));
    gys.push_back(static_cast<float>(s * *igx + c * *igy));
  }
  auto grid = std::make_shared<const masqiller_slope_critic::GradeGrid>(
    masqiller_slope_critic::GradeGrid::fromCells(xs, ys, gxs, gys, resolution_));
  std::lock_guard<std::mutex> lock(mutex_);
  grid_ = grid;
  grid_stamp_ = rclcpp::Time(msg->header.stamp, clock_->get_clock_type());
  ++msgs_;
}

void MasqillerSlopeCritic::score(CriticData & data)
{
  if (!enabled_) {
    return;
  }
  if (stall_) {
    const auto & q = data.state.pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const auto & pp = data.state.pose.pose.position;
    const rclcpp::Time now = clock_->now();
    bool fresh;
    double cvx, cvy;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      fresh = have_cmd_ && (now - cmd_stamp_).seconds() <= stall_cmd_max_age_;
      cvx = cmd_vx_;
      cvy = cmd_vy_;
    }
    if (stall_->update(now.seconds(), pp.x, pp.y, yaw, fresh, cvx, cvy)) {
      const auto & r = stall_->records().back();
      RCLCPP_INFO(
        logger_, "%s: stall recorded at (%.2f, %.2f), direction %.0f deg (frame %s; %zu active)", name_.c_str(),
        r.x, r.y, r.dir * 180.0 / M_PI, costmap_ros_->getGlobalFrameID().c_str(), stall_->records().size());
    }
    stall_->score(data.trajectories.x, data.trajectories.y, static_cast<float>(pp.x), static_cast<float>(pp.y),
      data.model_dt, data.costs);
  }
  std::shared_ptr<const masqiller_slope_critic::GradeGrid> grid;
  rclcpp::Time stamp;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    grid = grid_;
    stamp = grid_stamp_;
  }
  if (!grid) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: no elevation cells on '%s' yet: not scoring",
      name_.c_str(), cells_topic_.c_str());
    return;
  }
  const double age = (clock_->now() - stamp).seconds();
  if (max_age_ > 0.0 && age > max_age_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: elevation cells %.1f s old (> max_age %.1f): not scoring",
      name_.c_str(), age, max_age_);
    return;
  }
  const auto & p = data.state.pose.pose.position;
  const auto st = masqiller_slope_critic::scoreTrajectories(
    *grid, lim_, data.trajectories.x, data.trajectories.y, static_cast<float>(p.x), static_cast<float>(p.y),
    data.model_dt, step_, weight_, forbidden_cost_, data.costs);
  if (st.trajectories && st.forbidden * 2 > st.trajectories) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 5000, "%s: %zu/%zu trajectories over a slope limit (uphill %zu, downhill %zu, lateral %zu); "
      "grid %dx%d, %.1f s old", name_.c_str(), st.forbidden, st.trajectories, st.forbidden_up, st.forbidden_down,
      st.forbidden_lat, grid->w, grid->h, age);
  }
}

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::MasqillerSlopeCritic, mppi::critics::CriticFunction)
