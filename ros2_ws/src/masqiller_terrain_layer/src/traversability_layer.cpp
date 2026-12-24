#include "masqiller_terrain_layer/traversability_layer.hpp"

#include <algorithm>
#include <limits>
#include <cmath>
#include <sstream>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"

namespace masqiller_terrain_layer
{
namespace
{
std::vector<std::string> splitCsv(const std::string & s)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    item.erase(0, item.find_first_not_of(" \t"));
    item.erase(item.find_last_not_of(" \t") + 1);
    if (!item.empty()) {
      out.push_back(item);
    }
  }
  return out;
}

bool hasField(const sensor_msgs::msg::PointCloud2 & m, const std::string & f)
{
  for (const auto & fi : m.fields) {
    if (fi.name == f) {
      return true;
    }
  }
  return false;
}
}  // namespace

template<typename T>
T TraversabilityLayer::param(const std::string & name, const T & default_value)
{
  auto node = node_.lock();
  return node->declare_or_get_parameter<T>(name_ + "." + name, default_value);
}

void TraversabilityLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("traversability_layer: failed to lock node");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  enabled_ = param<bool>("enabled", true);
  cells_topic_ = param<std::string>("cells_topic", "/elevation_map/cells");
  joint_topic_ = param<std::string>("joint_states_topic", "/joint_states");
  width_joints_ = splitCsv(param<std::string>("width_joints", "width_left_joint,width_right_joint"));
  lift_joints_ = splitCsv(param<std::string>("lift_joints",
      "front_left_lift_joint,front_right_lift_joint,rear_left_lift_joint,rear_right_lift_joint"));
  uphill_min_dist_ = param<double>("uphill_min_distance", 0.3);
  transform_tolerance_ = param<double>("transform_tolerance", 0.3);
  footprint_clearing_ = param<bool>("footprint_clearing_enabled", true);
  // cost for cells the elevation map has never reported (0 = off: unseen cells add nothing, the old behaviour)
  unseen_cost_ = std::clamp(param<double>("unseen_cost", 0.0), 0.0, 252.0);

  CostParams p;
  p.step_free = param<double>("step_free_m", p.step_free);
  p.step_lethal = param<double>("step_lethal_m", p.step_lethal);
  p.slope_free = param<double>("slope_free_deg", p.slope_free);
  p.slope_margin = param<double>("slope_margin_deg", p.slope_margin);
  p.foreaft_lift = param<std::vector<double>>("foreaft_lift_m", p.foreaft_lift);
  p.foreaft_deg = param<std::vector<double>>("foreaft_limit_deg", p.foreaft_deg);
  p.side_width = param<std::vector<double>>("side_width_offset_m", p.side_width);
  p.side_deg_lift0 = param<std::vector<double>>("side_limit_deg_lift0", p.side_deg_lift0);
  p.side_deg_liftmax = param<std::vector<double>>("side_limit_deg_liftmax", p.side_deg_liftmax);
  p.lift_max = param<double>("lift_max_m", p.lift_max);
  p.uphill_free = param<double>("uphill_free_deg", p.uphill_free);
  p.uphill_full = param<double>("uphill_full_deg", p.uphill_full);
  p.uphill_cost = param<double>("uphill_cost", p.uphill_cost);
  p.uphill_lethal = param<bool>("uphill_lethal", p.uphill_lethal);
  p.rough_free = param<double>("rough_free_m", p.rough_free);
  p.rough_full = param<double>("rough_full_m", p.rough_full);
  p.rough_cost = param<double>("rough_cost", p.rough_cost);
  p.max_cost = param<double>("max_cost", p.max_cost);
  p.veg_cost = param<double>("veg_cost", p.veg_cost);
  p.veg_confirmed_cost = param<double>("veg_confirmed_cost", p.veg_confirmed_cost);
  p.veg_block_lethal = param<bool>("veg_block_lethal", p.veg_block_lethal);
  model_.setParams(p);

  rolling_window_ = layered_costmap_->isRolling();
  default_value_ = nav2_costmap_2d::NO_INFORMATION;
  matchSize();
  current_ = true;

  cells_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    cells_topic_, std::bind(&TraversabilityLayer::cellsCallback, this, std::placeholders::_1),
    nav2::qos::SensorDataQoS());
  joint_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    joint_topic_, std::bind(&TraversabilityLayer::jointCallback, this, std::placeholders::_1),
    nav2::qos::SensorDataQoS());
  RCLCPP_INFO(
    logger_, "%s: cells '%s' -> frame '%s'; step lethal %.3f m, slope limit at home width/lift 0 %.1f deg "
    "(-%.1f margin), uphill %.1f..%.1f deg -> %.0f", name_.c_str(), cells_topic_.c_str(),
    layered_costmap_->getGlobalFrameID().c_str(), p.step_lethal, model_.slopeLimit(0.0, 0.0), p.slope_margin,
    p.uphill_free, p.uphill_full, p.uphill_cost);
  if (unseen_cost_ > 0.0) {
    RCLCPP_INFO(logger_, "%s: unseen cells cost %.0f", name_.c_str(), unseen_cost_);
  }
}

void TraversabilityLayer::reset()
{
  resetMaps();
  current_ = true;
}

void TraversabilityLayer::cellsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = msg;
}

void TraversabilityLayer::jointCallback(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
  double w = 0.0, l = 0.0;
  int nw = 0, nl = 0;
  for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    const auto & n = msg->name[i];
    if (std::find(width_joints_.begin(), width_joints_.end(), n) != width_joints_.end()) {
      w += msg->position[i];
      ++nw;
    } else if (std::find(lift_joints_.begin(), lift_joints_.end(), n) != lift_joints_.end()) {
      l += msg->position[i];
      ++nl;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (nw) {
    width_offset_ = w / nw;
    have_joints_ = true;
  }
  if (nl) {
    lift_ = l / nl;
  }
}

void TraversabilityLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }
  if (!enabled_) {
    return;
  }
  sensor_msgs::msg::PointCloud2::ConstSharedPtr msg;
  double width, lift;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg = pending_;
    pending_.reset();
    width = width_offset_;
    lift = lift_;
  }
  useExtraBounds(min_x, min_y, max_x, max_y);
  if (msg && msg->width * msg->height > 0) {
    for (const char * f : {"x", "y", "slope_deg", "step_m", "rough_m", "grad_x", "grad_y"}) {
      if (!hasField(*msg, f)) {
        RCLCPP_ERROR_THROTTLE(logger_, *clock_, 5000, "%s: cell cloud has no field '%s'", name_.c_str(), f);
        return;
      }
    }
    const std::string gframe = layered_costmap_->getGlobalFrameID();
    tf2::Transform T;
    T.setIdentity();
    if (msg->header.frame_id != gframe) {
      try {
        geometry_msgs::msg::TransformStamped ts;
        try {
          ts = tf_->lookupTransform(gframe, msg->header.frame_id, tf2_ros::fromMsg(msg->header.stamp),
              tf2::durationFromSec(transform_tolerance_));
        } catch (const tf2::TransformException &) {
          ts = tf_->lookupTransform(gframe, msg->header.frame_id, tf2::TimePointZero);
        }
        const auto & t = ts.transform;
        T = tf2::Transform(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
            tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s: %s", name_.c_str(), e.what());
        return;
      }
    }
    double rr, rp, ryaw;
    tf2::Matrix3x3(T.getRotation()).getRPY(rr, rp, ryaw);
    const double cy = std::cos(ryaw), sy = std::sin(ryaw);
    const double limit = model_.slopeLimit(width, lift);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), isl(*msg, "slope_deg"),
    ist(*msg, "step_m"), iro(*msg, "rough_m"), igx(*msg, "grad_x"), igy(*msg, "grad_y");
    const bool has_veg = hasField(*msg, "veg");   // optional vegetation state (elevation_mapper veg_enabled)
    sensor_msgs::PointCloud2ConstIterator<float> iveg(*msg, has_veg ? "veg" : "x");
    double bx0 = 1e30, by0 = 1e30, bx1 = -1e30, by1 = -1e30;
    size_t lethal = 0, n = 0;
    for (; ix != ix.end(); ++ix, ++iy, ++isl, ++ist, ++iro, ++igx, ++igy, ++iveg) {
      const tf2::Vector3 p = T * tf2::Vector3(*ix, *iy, 0.0);
      unsigned int mx, my;
      if (!worldToMap(p.x(), p.y(), mx, my)) {
        continue;
      }
      CellTerrain c{*isl, *ist, *iro, std::numeric_limits<float>::quiet_NaN()};
      if (has_veg && std::isfinite(*iveg)) {
        c.veg = *iveg;
      }
      const double dx = p.x() - robot_x, dy = p.y() - robot_y, dist = std::hypot(dx, dy);
      if (dist > uphill_min_dist_ && std::isfinite(*igx) && std::isfinite(*igy)) {
        const double gx = cy * *igx - sy * *igy, gy = sy * *igx + cy * *igy;   // gradient in the global frame
        c.uphill_deg = static_cast<float>(std::atan((gx * dx + gy * dy) / dist) * 180.0 / M_PI);
      }
      const unsigned char cost = model_.cost(c, limit);
      setCost(mx, my, cost);
      lethal += cost == nav2_costmap_2d::LETHAL_OBSTACLE;
      ++n;
      bx0 = std::min(bx0, p.x());
      by0 = std::min(by0, p.y());
      bx1 = std::max(bx1, p.x());
      by1 = std::max(by1, p.y());
    }
    if (n) {
      touch(bx0, by0, min_x, min_y, max_x, max_y);
      touch(bx1, by1, min_x, min_y, max_x, max_y);
    }
    if (++msgs_ % 50 == 1) {
      RCLCPP_INFO(logger_, "%s: %zu cells (%zu lethal), slope limit %.1f deg (width %+.3f m, lift %.3f m%s)",
        name_.c_str(), n, lethal, limit, width, lift, have_joints_ ? "" : ", no joint_states yet");
    }
  }
  if (footprint_clearing_) {
    nav2_costmap_2d::transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);
    setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
    for (const auto & pt : transformed_footprint_) {
      touch(pt.x, pt.y, min_x, min_y, max_x, max_y);
    }
  }
}

void TraversabilityLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  updateWithMax(master_grid, min_i, min_j, max_i, max_j);
  if (unseen_cost_ > 0.0) {
    // this layer's grid matches the master (matchSize / same origin), so indices are shared
    unsigned char * master = master_grid.getCharMap();
    const unsigned int span = master_grid.getSizeInCellsX();
    const int i0 = std::max(0, min_i), j0 = std::max(0, min_j);
    const int i1 = std::min(static_cast<int>(span), max_i);
    const int j1 = std::min(static_cast<int>(master_grid.getSizeInCellsY()), max_j);
    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        const unsigned int k = j * span + i;
        master[k] = unseenCost(costmap_[k], master[k], unseen_cost_);
      }
    }
  }
  current_ = true;
}

}  // namespace masqiller_terrain_layer

PLUGINLIB_EXPORT_CLASS(masqiller_terrain_layer::TraversabilityLayer, nav2_costmap_2d::Layer)
