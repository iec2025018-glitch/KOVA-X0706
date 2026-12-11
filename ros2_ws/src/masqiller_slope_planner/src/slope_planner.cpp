#include "masqiller_slope_planner/slope_planner.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/time.hpp"
#include "tf2/utils.hpp"
#include "tf2_ros/buffer.hpp"

namespace masqiller_slope_planner
{

namespace
{
template<typename T>
T param(const nav2::LifecycleNode::SharedPtr & node, const std::string & name, const T & def)
{
  nav2::declare_parameter_if_not_declared(node, name, rclcpp::ParameterValue(def));
  T v;
  node->get_parameter(name, v);
  return v;
}

double yawOf(const geometry_msgs::msg::Pose & p)
{
  return tf2::getYaw(p.orientation);
}
}  // namespace

void SlopeLatticePlanner::configure(
  const nav2::LifecycleNode::WeakPtr & parent, std::string name, nav2::TransformBuffer::SharedPtr tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  global_frame_ = costmap_ros->getGlobalFrameID();
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  const std::string n = name + ".";
  PlannerParams p;
  cells_topic_ = param<std::string>(node, n + "cells_topic", "/elevation_map/cells");
  const double grade_res = param(node, n + "grade_resolution", 0.05);
  const double mem_size = param(node, n + "memory_size_m", 40.0);
  max_age_ = param(node, n + "max_age", 5.0);
  fill_radius_ = param(node, n + "unknown_fill_radius", 0.0);
  fill_min_share_ = param(node, n + "unknown_fill_min_share", 0.05);
  attitude_fill_radius_ = param(node, n + "attitude_fill_radius", 0.0);
  attitude_max_deg_ = param(node, n + "attitude_max_deg", 30.0);
  imu_topic_ = param<std::string>(node, n + "imu_topic", "/imu/data");
  p.lattice_res = param(node, n + "lattice_resolution", p.lattice_res);
  p.sample_step = param(node, n + "sample_step", p.sample_step);
  p.lattice_reach = param(node, n + "lattice_reach", p.lattice_reach);
  p.grade_window = param(node, n + "grade_window", p.grade_window);
  p.search_margin = param(node, n + "search_margin", p.search_margin);
  p.threads = param(node, n + "threads", p.threads);
  p.uphill_max_deg = param(node, n + "uphill_max_deg", p.uphill_max_deg);
  p.fallback_uphill_max_deg = param(node, n + "fallback_uphill_max_deg", p.fallback_uphill_max_deg);
  p.uphill_soft_fraction = param(node, n + "uphill_soft_fraction", p.uphill_soft_fraction);
  p.downhill_free_deg = param(node, n + "downhill_free_deg", p.downhill_free_deg);
  p.downhill_max_deg = param(node, n + "downhill_max_deg", p.downhill_max_deg);
  p.lateral_free_deg = param(node, n + "lateral_free_deg", p.lateral_free_deg);
  p.lateral_max_deg = param(node, n + "lateral_max_deg", p.lateral_max_deg);
  p.uphill_weight = param(node, n + "uphill_weight", p.uphill_weight);
  p.downhill_weight = param(node, n + "downhill_weight", p.downhill_weight);
  p.lateral_weight = param(node, n + "lateral_weight", p.lateral_weight);
  p.unseen_cost = param(node, n + "unseen_cost", p.unseen_cost);
  p.min_known_fraction = param(node, n + "min_known_fraction", p.min_known_fraction);
  p.costmap_weight = param(node, n + "costmap_weight", p.costmap_weight);
  p.lethal_cost = param(node, n + "lethal_cost", p.lethal_cost);
  p.allow_unknown = param(node, n + "allow_unknown", p.allow_unknown);
  p.turn_cost = param(node, n + "turn_cost", p.turn_cost);
  p.hairpin_cost = param(node, n + "hairpin_cost", p.hairpin_cost);
  p.start_clear_radius = param(node, n + "start_clear_radius", p.start_clear_radius);
  p.start_violation_cost = param(node, n + "start_violation_cost", p.start_violation_cost);
  p.goal_tolerance = param(node, n + "tolerance", p.goal_tolerance);
  p.max_planning_time = param(node, n + "max_planning_time", p.max_planning_time);
  p.max_expansions = static_cast<std::size_t>(
    param(node, n + "max_expansions", static_cast<int>(p.max_expansions)));
  p.shortcut = param(node, n + "shortcut", p.shortcut);
  p.shortcut_slack = param(node, n + "shortcut_slack", p.shortcut_slack);
  p.shortcut_window = param(node, n + "shortcut_window", p.shortcut_window);
  p.path_resolution = param(node, n + "path_resolution", p.path_resolution);
  p.hysteresis = param(node, n + "hysteresis", p.hysteresis);
  p.hysteresis_radius = param(node, n + "hysteresis_radius", p.hysteresis_radius);
  planner_.setParams(p);
  memory_.configure(grade_res, mem_size);

  sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    cells_topic_, std::bind(&SlopeLatticePlanner::cellsCallback, this, std::placeholders::_1),
    nav2::qos::SensorDataQoS());
  if (attitude_fill_radius_ > 0.0 && !imu_topic_.empty()) {
    imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, [this](const sensor_msgs::msg::Imu::ConstSharedPtr m) {
        const auto & q = m->orientation;
        if (std::fabs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) > 0.1) {
          return;   // no orientation estimate
        }
        double r, pch, y;
        tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(r, pch, y);
        std::lock_guard<std::mutex> lock(mutex_);
        imu_roll_ = r;
        imu_pitch_ = pch;
        imu_stamp_ = clock_->now();
        have_imu_ = true;
      }, nav2::qos::SensorDataQoS());
  }
  RCLCPP_INFO(
    logger_, "%s: SlopeLatticePlanner on '%s' (memory %.0f m @ %.2f m), lattice %.2f m, reach %d cells, margin %.1f m; "
    "uphill max %.1f deg (fallback %.1f, soft from %.0f%%), downhill %.1f/%.1f, lateral %.1f/%.1f deg; weights "
    "up %.1f down %.1f lat %.1f unseen %.2f costmap %.2f; turn %.2f/rad + hairpin %.2f; lethal >= %d; budget %.2f s; "
    "unknown fill radius %.2f m (min share %.2f), attitude fill radius %.2f m",
    name_.c_str(), cells_topic_.c_str(), mem_size, grade_res, p.lattice_res, p.lattice_reach, p.search_margin,
    p.uphill_max_deg,
    p.fallback_uphill_max_deg, 100.0 * p.uphill_soft_fraction, p.downhill_free_deg, p.downhill_max_deg,
    p.lateral_free_deg, p.lateral_max_deg, p.uphill_weight, p.downhill_weight, p.lateral_weight, p.unseen_cost,
    p.costmap_weight, p.turn_cost, p.hairpin_cost, p.lethal_cost, p.max_planning_time, fill_radius_,
    fill_min_share_, attitude_fill_radius_);
}

void SlopeLatticePlanner::cleanup()
{
  sub_.reset();
  imu_sub_.reset();
  std::lock_guard<std::mutex> lock(mutex_);
  memory_.clear();
  prev_path_.clear();
}

void SlopeLatticePlanner::activate() {}

void SlopeLatticePlanner::deactivate() {}

void SlopeLatticePlanner::cellsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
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
  // cloud frame -> costmap global frame (gravity-aligned frames: yaw + translation, as the slope critic)
  double c = 1.0, s = 0.0, tx = 0.0, ty = 0.0;
  if (!msg->header.frame_id.empty() && msg->header.frame_id != global_frame_) {
    try {
      const auto ts = tf_->lookupTransform(global_frame_, msg->header.frame_id, tf2::TimePointZero);
      const auto & q = ts.transform.rotation;
      double r, pt, yaw;
      tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(r, pt, yaw);
      c = std::cos(yaw);
      s = std::sin(yaw);
      tx = ts.transform.translation.x;
      ty = ts.transform.translation.y;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: %s", name_.c_str(), e.what());
      return;
    }
  }
  const std::size_t n = static_cast<std::size_t>(msg->width) * msg->height;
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
  std::lock_guard<std::mutex> lock(mutex_);
  memory_.integrate(xs, ys, gxs, gys);
  cells_stamp_ = rclcpp::Time(msg->header.stamp, clock_->get_clock_type());
  ++msgs_;
}

PlanResult SlopeLatticePlanner::planLeg(
  const CostView & cv, const GradeMemory & mem, const Pose2 & s, const Pose2 & g,
  const std::function<bool()> & cancel_checker)
{
  const bool same_goal = std::hypot(g.x - prev_gx_, g.y - prev_gy_) < 0.05;
  PlanResult r = planner_.plan(mem, cv, s, g, same_goal ? &prev_path_ : nullptr, cancel_checker);
  if (r.status == Status::kOk) {
    prev_path_.clear();
    prev_path_.reserve(r.path.size());
    for (const auto & q : r.path) {
      prev_path_.emplace_back(q.x, q.y);
    }
    prev_gx_ = g.x;
    prev_gy_ = g.y;
  }
  return r;
}

nav_msgs::msg::Path SlopeLatticePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  const std::vector<geometry_msgs::msg::PoseStamped> & viapoints, std::function<bool()> cancel_checker)
{
  // costmap snapshot
  CostView cv;
  {
    auto * cm = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
    cv.ox = cm->getOriginX();
    cv.oy = cm->getOriginY();
    cv.res = cm->getResolution();
    cv.w = static_cast<int>(cm->getSizeInCellsX());
    cv.h = static_cast<int>(cm->getSizeInCellsY());
    const unsigned char * d = cm->getCharMap();
    cv.cost.assign(d, d + static_cast<std::size_t>(cv.w) * cv.h);
  }
  // grade memory snapshot (the callback must never wait on a search)
  GradeMemory mem;
  rclcpp::Time stamp;
  std::size_t msgs;
  bool imu_ok = false;
  double roll = 0.0, pitch = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mem = memory_;
    stamp = cells_stamp_;
    msgs = msgs_;
    imu_ok = have_imu_ && (clock_->now() - imu_stamp_).seconds() < 1.0;
    roll = imu_roll_;
    pitch = imu_pitch_;
  }
  if (attitude_fill_radius_ > 0.0) {
    // unseen ground under / around the robot = the plane of its own attitude (IMU roll / pitch + map heading:
    // body z axis n -> ground gradient (-nx / nz, -ny / nz)); gate p3: at the goal-3 spot (10-11 deg) the departure
    // directions were unseen and the plan went up the fall line
    tf2::Quaternion qq(
      start.pose.orientation.x, start.pose.orientation.y, start.pose.orientation.z, start.pose.orientation.w);
    if (imu_ok) {
      qq.setRPY(roll, pitch, yawOf(start.pose));   // IMU tilt, map heading
    } else {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 10000, "%s: no IMU attitude on '%s' (< 1 s old): attitude fill uses the "
        "start pose tilt", name_.c_str(), imu_topic_.c_str());
    }
    const struct {double x, y, z, w;} q{qq.x(), qq.y(), qq.z(), qq.w()};
    const double nx = 2.0 * (q.x * q.z + q.w * q.y), ny = 2.0 * (q.y * q.z - q.w * q.x);
    const double nz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    if (nz > std::cos(attitude_max_deg_ * M_PI / 180.0)) {
      mem.fillDisc(
        start.pose.position.x, start.pose.position.y, attitude_fill_radius_, static_cast<float>(-nx / nz),
        static_cast<float>(-ny / nz));
    }
  }
  if (fill_radius_ > 0.0) {
    mem.fillUnknown(fill_radius_, fill_min_share_);   // estimate the unseen ground from the seen ground around it
  }
  if (msgs == 0) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 10000, "%s: no elevation cells on '%s' yet: planning with unknown "
      "terrain (unseen cost only)", name_.c_str(), cells_topic_.c_str());
  } else if (max_age_ > 0.0 && (clock_->now() - stamp).seconds() > max_age_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 10000, "%s: elevation cells %.1f s old: planning on the remembered "
      "terrain", name_.c_str(), (clock_->now() - stamp).seconds());
  }

  std::vector<Pose2> pts{{start.pose.position.x, start.pose.position.y, yawOf(start.pose)}};
  for (const auto & v : viapoints) {
    pts.push_back({v.pose.position.x, v.pose.position.y, yawOf(v.pose)});
  }
  pts.push_back({goal.pose.position.x, goal.pose.position.y, yawOf(goal.pose)});

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = clock_->now();
  for (std::size_t leg = 0; leg + 1 < pts.size(); ++leg) {
    const PlanResult r = planLeg(cv, mem, pts[leg], pts[leg + 1], cancel_checker);
    char buf[512];
    std::snprintf(
      buf, sizeof(buf), "(%.2f, %.2f) -> (%.2f, %.2f): %s%s; %.1f ms (edges %.1f, h %.1f, search %.1f), %zu exp; "
      "%.2f m (straight %.2f), %zu corners, %d hairpins, max up %.1f / down %.1f / lat %.1f deg (limit up %.1f), "
      "unknown %.0f%%%s%s", pts[leg].x, pts[leg].y, pts[leg + 1].x, pts[leg + 1].y, statusName(r.status),
      r.used_fallback ? " (FALLBACK limit)" : "", r.ms_total, r.ms_edges, r.ms_heuristic, r.ms_search,
      r.expansions, r.length, std::hypot(pts[leg + 1].x - pts[leg].x, pts[leg + 1].y - pts[leg].y),
      r.nodes.size(), r.hairpins, r.max_uphill_deg, r.max_downhill_deg, r.max_lateral_deg, r.uphill_limit_deg,
      100.0 * r.unknown_share, r.message.empty() ? "" : ": ", r.message.c_str());
    if (r.status != Status::kOk) {
      RCLCPP_WARN(logger_, "%s: %s", name_.c_str(), buf);
    } else {
      RCLCPP_INFO(logger_, "%s: %s", name_.c_str(), buf);
    }
    switch (r.status) {
      case Status::kOk:
        break;
      case Status::kStartOutside:
        throw nav2_core::StartOutsideMapBounds(name_ + ": start outside the global costmap");
      case Status::kGoalOutside:
        throw nav2_core::GoalOutsideMapBounds(name_ + ": goal outside the global costmap");
      case Status::kGoalOccupied:
        throw nav2_core::GoalOccupied(name_ + ": " + r.message);
      case Status::kTimeout:
        throw nav2_core::PlannerTimedOut(name_ + ": " + r.message);
      case Status::kCancelled:
        throw nav2_core::PlannerCancelled(name_ + ": cancelled");
      case Status::kNoPath:
      default:
        throw nav2_core::NoValidPathCouldBeFound(name_ + ": " + r.message);
    }
    for (std::size_t i = (leg == 0 ? 0 : 1); i < r.path.size(); ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = r.path[i].x;
      ps.pose.position.y = r.path[i].y;
      ps.pose.position.z = 0.0;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, r.path[i].yaw);
      ps.pose.orientation.x = q.x();
      ps.pose.orientation.y = q.y();
      ps.pose.orientation.z = q.z();
      ps.pose.orientation.w = q.w();
      path.poses.push_back(ps);
    }
  }
  return path;
}

}  // namespace masqiller_slope_planner

PLUGINLIB_EXPORT_CLASS(masqiller_slope_planner::SlopeLatticePlanner, nav2_core::GlobalPlanner)
