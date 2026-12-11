#include "masqiller_slope_critic/slope_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace masqiller_slope_critic
{
namespace
{
constexpr double kRad2Deg = 180.0 / M_PI;

double ramp01(double v, double lo, double hi)
{
  if (hi <= lo) {
    return v >= hi ? 1.0 : 0.0;
  }
  return std::clamp((v - lo) / (hi - lo), 0.0, 1.0);
}
}  // namespace

bool GradeGrid::lookup(double x, double y, float & gxo, float & gyo) const
{
  if (w <= 0 || h <= 0) {
    return false;
  }
  const int c = static_cast<int>(std::floor((x - ox) / res));
  const int r = static_cast<int>(std::floor((y - oy) / res));
  if (c < 0 || r < 0 || c >= w || r >= h) {
    return false;
  }
  const std::size_t i = static_cast<std::size_t>(r) * w + c;
  gxo = gx[i];
  gyo = gy[i];
  return std::isfinite(gxo) && std::isfinite(gyo);
}

GradeGrid GradeGrid::fromCells(
  const std::vector<float> & x, const std::vector<float> & y, const std::vector<float> & gxs,
  const std::vector<float> & gys, double res, int max_cells)
{
  GradeGrid g;
  g.res = res;
  const std::size_t n = std::min({x.size(), y.size(), gxs.size(), gys.size()});
  double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i])) {
      continue;
    }
    x0 = std::min(x0, static_cast<double>(x[i]));
    y0 = std::min(y0, static_cast<double>(y[i]));
    x1 = std::max(x1, static_cast<double>(x[i]));
    y1 = std::max(y1, static_cast<double>(y[i]));
  }
  if (x1 < x0) {
    return g;
  }
  g.ox = x0 - 0.5 * res;
  g.oy = y0 - 0.5 * res;
  g.w = std::min(max_cells, static_cast<int>(std::floor((x1 - g.ox) / res)) + 1);
  g.h = std::min(max_cells, static_cast<int>(std::floor((y1 - g.oy) / res)) + 1);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  g.gx.assign(static_cast<std::size_t>(g.w) * g.h, nan);
  g.gy.assign(static_cast<std::size_t>(g.w) * g.h, nan);
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i])) {
      continue;
    }
    const int c = static_cast<int>(std::floor((x[i] - g.ox) / res));
    const int r = static_cast<int>(std::floor((y[i] - g.oy) / res));
    if (c < 0 || r < 0 || c >= g.w || r >= g.h) {
      continue;
    }
    const std::size_t k = static_cast<std::size_t>(r) * g.w + c;
    g.gx[k] = gxs[i];
    g.gy[k] = gys[i];
  }
  return g;
}

double interp(double x, const std::vector<double> & xs, const std::vector<double> & ys)
{
  const std::size_t n = std::min(xs.size(), ys.size());
  if (n == 0) {
    return 0.0;
  }
  if (n == 1 || x <= xs[0]) {
    return ys[0];
  }
  for (std::size_t i = 1; i < n; ++i) {
    if (x <= xs[i]) {
      const double f = (x - xs[i - 1]) / std::max(xs[i] - xs[i - 1], 1e-12);
      return ys[i - 1] + f * (ys[i] - ys[i - 1]);
    }
  }
  return ys[n - 1];
}

SegmentEval evalSegment(const SlopeLimits & lim, float gx, float gy, float dx, float dy, float dt)
{
  SegmentEval e;
  const double len = std::hypot(dx, dy);
  const double speed = dt > 0.0f ? len / dt : 0.0;
  const bool slow = speed < lim.min_speed;
  if (len <= 1e-6 || !std::isfinite(gx) || !std::isfinite(gy) ||
    (slow && (!lim.score_slow || len < lim.slow_min_dist)))
  {
    return e;
  }
  e.scored = true;
  const double ux = dx / len, uy = dy / len;
  const double along = std::atan(gx * ux + gy * uy) * kRad2Deg;
  const double lateral = std::atan(std::abs(gx * uy - gy * ux)) * kRad2Deg;
  e.along_deg = static_cast<float>(along);
  e.lateral_deg = static_cast<float>(lateral);

  // slow (creep / standing) segments: the wheel must HOLD the grade -> limit at 0 m/s
  const double up_max = interp(slow ? 0.0 : speed, lim.uphill_speed, lim.uphill_max_deg);
  double soft = 0.0;
  if (along >= up_max) {
    e.forbidden |= kUphill;
  }
  soft = std::max(soft, ramp01(along, lim.uphill_soft_fraction * up_max, up_max));
  if (-along >= lim.downhill_max_deg) {
    e.forbidden |= kDownhill;
  }
  soft = std::max(soft, ramp01(-along, lim.downhill_free_deg, lim.downhill_max_deg));
  if (lateral >= lim.lateral_max_deg) {
    e.forbidden |= kLateral;
  }
  soft = std::max(soft, ramp01(lateral, lim.lateral_free_deg, lim.lateral_max_deg));
  e.soft = static_cast<float>(soft);
  return e;
}

ScoreStats scoreTrajectories(
  const GradeGrid & grid, const SlopeLimits & lim, const Eigen::ArrayXXf & x, const Eigen::ArrayXXf & y,
  float x0, float y0, float model_dt, int step, float weight, float forbidden_cost, Eigen::ArrayXf & costs)
{
  ScoreStats st;
  const Eigen::Index B = x.rows(), T = x.cols();
  step = std::max(step, 1);
  st.trajectories = static_cast<std::size_t>(B);
  const float seg_dt = model_dt * static_cast<float>(step);
  for (Eigen::Index b = 0; b < B; ++b) {
    float px = x0, py = y0;
    double soft_sum = 0.0;
    int scored = 0, forb = 0;
    unsigned why = kNone;
    for (Eigen::Index t = step - 1; t < T; t += step) {
      const float qx = x(b, t), qy = y(b, t);
      ++st.segments;
      float gx, gy;
      if (grid.lookup(0.5 * (px + qx), 0.5 * (py + qy), gx, gy)) {
        const SegmentEval e = evalSegment(lim, gx, gy, qx - px, qy - py, seg_dt);
        if (e.scored) {
          ++scored;
          soft_sum += e.soft;
          if (e.forbidden) {
            ++forb;
            why |= e.forbidden;
          }
        }
      }
      px = qx;
      py = qy;
    }
    st.segments_scored += static_cast<std::size_t>(scored);
    if (scored == 0) {
      continue;
    }
    costs(b) += static_cast<float>(weight * soft_sum / scored + forbidden_cost * forb / scored);
    if (forb) {
      ++st.forbidden;
      st.forbidden_up += (why & kUphill) ? 1 : 0;
      st.forbidden_down += (why & kDownhill) ? 1 : 0;
      st.forbidden_lat += (why & kLateral) ? 1 : 0;
    }
  }
  return st;
}

}  // namespace masqiller_slope_critic
