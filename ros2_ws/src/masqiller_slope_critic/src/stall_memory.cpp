#include "masqiller_slope_critic/stall_memory.hpp"

#include <algorithm>
#include <cmath>

namespace masqiller_slope_critic
{
namespace
{
double angDiff(double a, double b)
{
  double d = std::fmod(a - b + M_PI, 2.0 * M_PI);
  if (d < 0.0) {
    d += 2.0 * M_PI;
  }
  return std::abs(d - M_PI);
}
}  // namespace

bool StallMemory::update(double t, double x, double y, double yaw, bool have_cmd, double cmd_vx, double cmd_vy)
{
  rx_ = x;
  ry_ = y;
  // forget records far away or old
  rec_.erase(std::remove_if(rec_.begin(), rec_.end(), [&](const StallRecord & r) {
      return std::hypot(r.x - x, r.y - y) > p_.forget_dist || t - r.t > p_.ttl || t < r.t;
    }), rec_.end());

  const double v = std::hypot(cmd_vx, cmd_vy);
  if (!have_cmd || v < p_.min_cmd) {
    cand_ = false;
    return false;
  }
  const double dir = yaw + std::atan2(cmd_vy, cmd_vx);
  const double cone = p_.cone_deg * M_PI / 180.0;
  if (cand_) {
    const double mean = std::atan2(csy_, csx_);
    if (std::hypot(x - cx_, y - cy_) > p_.max_move || angDiff(dir, mean) > cone || t < ct_) {
      cand_ = false;
    }
  }
  if (!cand_) {
    cand_ = true;
    cx_ = x;
    cy_ = y;
    ct_ = t;
    csx_ = std::cos(dir);
    csy_ = std::sin(dir);
    cl_ = 0.0;
    clt_ = t;
    return false;
  }
  csx_ += std::cos(dir);
  csy_ += std::sin(dir);
  cl_ += v * std::max(0.0, t - clt_);
  clt_ = t;
  if (t - ct_ < p_.stall_time || std::hypot(x - cx_, y - cy_) > p_.move_fraction * cl_) {
    return false;
  }
  StallRecord r;
  r.x = cx_;
  r.y = cy_;
  r.dir = std::atan2(csy_, csx_);
  r.t = t;
  rec_.push_back(r);
  if (rec_.size() > p_.max_records) {
    rec_.erase(rec_.begin());
  }
  cand_ = false;   // a new candidate starts next cycle (a further stall in another direction is recorded too)
  return true;
}

std::size_t StallMemory::score(
  const Eigen::ArrayXXf & x, const Eigen::ArrayXXf & y, float x0, float y0, float model_dt,
  Eigen::ArrayXf & costs) const
{
  std::vector<double> dirs;
  for (const auto & r : rec_) {
    if (std::hypot(r.x - rx_, r.y - ry_) <= p_.radius) {
      dirs.push_back(r.dir);
    }
  }
  if (dirs.empty() || x.cols() == 0) {
    return 0;
  }
  const Eigen::Index T = x.cols();
  const Eigen::Index k = std::clamp<Eigen::Index>(
    static_cast<Eigen::Index>(std::lround(p_.horizon / std::max(model_dt, 1e-3f))) - 1, 0, T - 1);
  const double cone = p_.cone_deg * M_PI / 180.0;
  std::size_t n = 0;
  for (Eigen::Index b = 0; b < x.rows(); ++b) {
    const double dx = x(b, k) - x0, dy = y(b, k) - y0;
    if (std::hypot(dx, dy) < p_.min_disp) {
      continue;
    }
    const double d = std::atan2(dy, dx);
    for (const double s : dirs) {
      if (angDiff(d, s) <= cone) {
        costs(b) += p_.cost;
        ++n;
        break;
      }
    }
  }
  return n;
}

}  // namespace masqiller_slope_critic
