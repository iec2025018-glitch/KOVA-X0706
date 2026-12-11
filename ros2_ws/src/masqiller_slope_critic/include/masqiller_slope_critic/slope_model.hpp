// Direction-aware slope limits for a swerve rover (pure C++ + Eigen, no ROS): unit-testable core of
// mppi::critics::MasqillerSlopeCritic.
//
// A swerve robot's wheels roll along its travel direction, so the drive motors only fight the grade ALONG the
// direction of travel; the grade across it loads wheel side grip, not motor torque. For each trajectory segment
// the model splits the terrain gradient g (dz/dx, dz/dy) into
//   along   = g . d        (d = unit travel direction; > 0 climbing, < 0 descending)
//   lateral = |g x d|
// and checks
//   uphill   atan(along)  against a speed-dependent motor limit (hold at 0 m/s ... climb at cruise speed),
//   downhill atan(-along) against the braking limit,
//   lateral  atan(lateral) against the side-grip limit.
// Body tip-over stability (fore/aft vs side, width/lift dependent) is left to the costmap terrain layer.
#pragma once

#include <Eigen/Dense>

#include <cstddef>
#include <vector>

namespace masqiller_slope_critic
{

/// Gradient grid (row-major, rows = y, cols = x), NaN = unknown.
struct GradeGrid
{
  double ox{0.0}, oy{0.0};   // world coordinates of the lower-left corner of cell (0, 0)
  double res{0.05};
  int w{0}, h{0};
  std::vector<float> gx, gy;

  /// Nearest-cell gradient; false outside the grid or unknown.
  bool lookup(double x, double y, float & gxo, float & gyo) const;

  /// Build from scattered cell centres (x, y, gx, gy). Grid bounds = point bounds (+ half a cell), at most
  /// max_cells per side (points outside are dropped). Later points overwrite earlier ones in the same cell.
  static GradeGrid fromCells(
    const std::vector<float> & x, const std::vector<float> & y, const std::vector<float> & gx,
    const std::vector<float> & gy, double res, int max_cells = 1000);
};

struct SlopeLimits
{
  // uphill (deg of along-track grade) vs travel speed (m/s), linear interpolation, clamped at the ends
  std::vector<double> uphill_speed{0.0, 0.1, 0.3};
  std::vector<double> uphill_max_deg{2.9, 2.6, 2.0};
  double uphill_soft_fraction{0.5};   // soft cost ramps from this fraction of the speed-dependent limit
  double downhill_free_deg{7.6};
  double downhill_max_deg{12.0};
  double lateral_free_deg{15.0};
  double lateral_max_deg{20.0};
  // m/s: slower segments (creeping, standing, turning on the spot) are scored against the HOLD limit (uphill limit
  // at 0 m/s) when score_slow is set (12 Dec: creeping up a forbidden grade used to cost nothing), else skipped (the
  // pre-12-Dec behaviour). Segments shorter than slow_min_dist m have no usable direction and are never scored.
  double min_speed{0.03};
  bool score_slow{true};
  double slow_min_dist{0.001};
};

enum Violation : unsigned { kNone = 0, kUphill = 1, kDownhill = 2, kLateral = 4 };

struct SegmentEval
{
  float soft{0.0f};          // 0..1, the worst normalised exceedance of the free band
  unsigned forbidden{kNone};  // bit set of Violation
  float along_deg{0.0f};
  float lateral_deg{0.0f};
  bool scored{false};
};

double interp(double x, const std::vector<double> & xs, const std::vector<double> & ys);

/// One segment: gradient (gx, gy), displacement (dx, dy) over dt seconds.
SegmentEval evalSegment(const SlopeLimits & lim, float gx, float gy, float dx, float dy, float dt);

struct ScoreStats
{
  std::size_t trajectories{0};
  std::size_t forbidden{0};            // trajectories with at least one forbidden segment
  std::size_t forbidden_up{0}, forbidden_down{0}, forbidden_lat{0};
  std::size_t segments{0}, segments_scored{0};
};

/// Adds to costs(b) for every trajectory b of x/y (batch x time_steps, positions after each model_dt step; the
/// robot is at (x0, y0) before step 0). Segments span `step` time steps; the gradient is taken at the midpoint.
///   costs(b) += weight * mean_seg(soft) + forbidden_cost * (forbidden segments / scored segments)
/// Unknown cells are skipped; slow segments see the hold limit (or are skipped, SlopeLimits::score_slow).
ScoreStats scoreTrajectories(
  const GradeGrid & grid, const SlopeLimits & lim, const Eigen::ArrayXXf & x, const Eigen::ArrayXXf & y,
  float x0, float y0, float model_dt, int step, float weight, float forbidden_cost, Eigen::ArrayXf & costs);

}  // namespace masqiller_slope_critic
