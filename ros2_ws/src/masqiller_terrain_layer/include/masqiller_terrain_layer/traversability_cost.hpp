// Pure traversability cost model (no ROS): unit-testable.
#pragma once

#include <vector>

namespace masqiller_terrain_layer
{

/// Piecewise-linear interpolation, clamped at the ends. xs ascending.
double interp(double x, const std::vector<double> & xs, const std::vector<double> & ys);

/// 0 below lo, 1 above hi, linear in between.
double ramp01(double v, double lo, double hi);

struct CostParams
{
  // step height (m): free below step_free, cost ramps to max_cost, lethal at/above step_lethal
  double step_free{0.02};
  double step_lethal{0.05};
  // slope (deg): free below slope_free; lethal at the stability limit minus slope_margin
  double slope_free{5.0};
  double slope_margin{2.0};
  // stability limits: fore/aft vs mean lift (m); side slope vs mean width offset (m) at lift 0 / lift max
  std::vector<double> foreaft_lift{0.0, 0.04, 0.08};
  std::vector<double> foreaft_deg{24.0, 22.0, 20.0};
  std::vector<double> side_width{-0.12, 0.0, 0.108};
  std::vector<double> side_deg_lift0{18.0, 30.0, 30.0};
  std::vector<double> side_deg_liftmax{13.0, 30.0, 30.0};
  double lift_max{0.08};
  // uphill (deg of grade along the travel direction): the real drive motors hold only ~4-8 deg
  double uphill_free{4.0};
  double uphill_full{8.0};
  double uphill_cost{180.0};      // cost at/above uphill_full (non-lethal unless uphill_lethal)
  bool uphill_lethal{false};
  // roughness (m, std of detrended height)
  double rough_free{0.01};
  double rough_full{0.04};
  double rough_cost{120.0};
  // highest non-lethal cost written (below INSCRIBED_INFLATED_OBSTACLE = 253)
  double max_cost{200.0};
  // vegetation (optional 'veg' field of the cell cloud, elevation_mapper veg_enabled; grass fix 24 Dec): the map's
  // z / step / slope are the support surface under the vegetation, 'veg' says 1 vegetation (seen), 2 confirmed by the
  // wheels, 3 impassable for this motor (the wheels stalled at the torque limit in it)
  double veg_cost{40.0};            // cost of vegetation cells (slower, more drag: prefer open ground if equal)
  double veg_confirmed_cost{20.0};  // ... after the wheels drove it at low load
  bool veg_block_lethal{true};      // veg 3 -> LETHAL
};

struct CellTerrain
{
  float slope_deg;   // NaN = unknown
  float step_m;      // NaN = unknown
  float rough_m;     // NaN = unknown
  float uphill_deg;  // grade along the travel direction, + = rising (NaN = unknown / not used)
  float veg{0.0f};   // 0 none / no field, 1 vegetation, 2 confirmed by the wheels, 3 impassable for this motor
};

class TraversabilityModel
{
public:
  explicit TraversabilityModel(const CostParams & p = CostParams()) : p_(p) {}
  void setParams(const CostParams & p) {p_ = p;}
  const CostParams & params() const {return p_;}
  /// Slope limit (deg) for the measured mean width offset and lift. The robot may cross a slope at any
  /// heading, so the limit is the weaker of the fore/aft and the side limit.
  double slopeLimit(double width_offset, double lift) const;
  /// 0..max_cost, or 254 (LETHAL_OBSTACLE).
  unsigned char cost(const CellTerrain & c, double slope_limit_deg) const;

private:
  CostParams p_;
};

/// Master-grid cost of a cell the terrain layer has not seen (its own grid still NO_INFORMATION = 255), e.g. the
/// slope beyond the D435i's view that static/scan layers call free (Rubicon goal 6: the global plan kept detouring
/// through unseen terrain into a bowl). unseen_cost 0 = off (default). Seen cells (layer value != 255) and cells no
/// layer knows (master 255: left to the planner's allow_unknown) are unchanged; otherwise the master cost is raised
/// to at least unseen_cost, capped below INSCRIBED_INFLATED_OBSTACLE (253) so unseen terrain is never lethal.
inline unsigned char unseenCost(unsigned char layer, unsigned char master, double unseen_cost)
{
  constexpr unsigned char kNoInformation = 255;
  if (unseen_cost <= 0.0 || layer != kNoInformation || master == kNoInformation) {
    return master;
  }
  const unsigned char u = static_cast<unsigned char>(unseen_cost >= 252.0 ? 252.0 : unseen_cost + 0.5);
  return master < u ? u : master;
}

}  // namespace masqiller_terrain_layer
