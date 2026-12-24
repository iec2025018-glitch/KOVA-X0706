#include "masqiller_terrain_layer/traversability_cost.hpp"

#include <algorithm>
#include <cmath>

namespace masqiller_terrain_layer
{

double interp(double x, const std::vector<double> & xs, const std::vector<double> & ys)
{
  const size_t n = std::min(xs.size(), ys.size());
  if (n == 0) {
    return 0.0;
  }
  if (n == 1 || x <= xs[0]) {
    return ys[0];
  }
  for (size_t i = 1; i < n; ++i) {
    if (x <= xs[i]) {
      const double f = (x - xs[i - 1]) / std::max(xs[i] - xs[i - 1], 1e-12);
      return ys[i - 1] + f * (ys[i] - ys[i - 1]);
    }
  }
  return ys[n - 1];
}

double ramp01(double v, double lo, double hi)
{
  if (hi <= lo) {
    return v >= hi ? 1.0 : 0.0;
  }
  return std::clamp((v - lo) / (hi - lo), 0.0, 1.0);
}

double TraversabilityModel::slopeLimit(double width_offset, double lift) const
{
  const double fa = interp(lift, p_.foreaft_lift, p_.foreaft_deg);
  const double s0 = interp(width_offset, p_.side_width, p_.side_deg_lift0);
  const double s1 = interp(width_offset, p_.side_width, p_.side_deg_liftmax);
  const double f = p_.lift_max > 0 ? std::clamp(lift / p_.lift_max, 0.0, 1.0) : 0.0;
  return std::min(fa, s0 + f * (s1 - s0));
}

unsigned char TraversabilityModel::cost(const CellTerrain & c, double slope_limit_deg) const
{
  constexpr unsigned char kLethal = 254;
  double cost = 0.0;
  if (p_.veg_block_lethal && c.veg >= 2.5f) {
    return kLethal;
  }
  if (c.veg >= 0.5f) {
    cost = c.veg >= 1.5f ? p_.veg_confirmed_cost : p_.veg_cost;
  }
  if (std::isfinite(c.step_m)) {
    if (c.step_m >= p_.step_lethal) {
      return kLethal;
    }
    cost = std::max(cost, p_.max_cost * ramp01(c.step_m, p_.step_free, p_.step_lethal));
  }
  if (std::isfinite(c.slope_deg)) {
    const double lethal = slope_limit_deg - p_.slope_margin;
    if (c.slope_deg >= lethal) {
      return kLethal;
    }
    cost = std::max(cost, p_.max_cost * ramp01(c.slope_deg, p_.slope_free, lethal));
  }
  if (std::isfinite(c.uphill_deg)) {
    if (p_.uphill_lethal && c.uphill_deg >= p_.uphill_full) {
      return kLethal;
    }
    cost = std::max(cost, p_.uphill_cost * ramp01(c.uphill_deg, p_.uphill_free, p_.uphill_full));
  }
  if (std::isfinite(c.rough_m)) {
    cost = std::max(cost, p_.rough_cost * ramp01(c.rough_m, p_.rough_free, p_.rough_full));
  }
  return static_cast<unsigned char>(std::clamp(std::round(cost), 0.0, std::min(p_.max_cost, 252.0)));
}

}  // namespace masqiller_terrain_layer
