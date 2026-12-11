// Direction-aware (switchback-capable) lattice search for the masqiller swerve rover (pure C++, no ROS): unit-tested
// core of the Nav2 global planner masqiller_slope_planner::SlopeLatticePlanner (12 Dec 2026).
//
// Why: with the JGB37-520 330 rpm motor (eta 0.297) the rover climbs only ~2-2.5 deg ALONG its travel direction, but
// descends up to ~10.6 deg and crosses slopes up to 15-20 deg sideways. An isotropic planner (Smac 2D) plans straight
// up the fall line; this one plans in (x, y, travel direction) so it can traverse a slope diagonally (switchbacks).
// A swerve robot can crab, so the heading is the TRAVEL direction, not the body yaw.
//
// Search
//   lattice   cells of lattice_res (default 0.1 m) over the start/goal box + search_margin; travel directions =
//             the primitive moves within lattice_reach cells (2: the 16-connected moves 0, 26.6, 45, 63.4, 90 ...
//             deg; default 3: 32 directions, adds 18.4 / 33.7 deg), i.e. straight primitives of 0.1-0.32 m.
//             The direction set decides how steep a plane can be switchbacked: the steepest non-contour move is
//             63.4 (16) / 71.6 (32) deg off the fall line, so a 2 deg along-track limit climbs 4.5 / 6.3 deg planes.
//   edge      p -> q sampled every sample_step (terrain gradient g of the nearest map cell):
//               along = atan(g . u) (> 0 climbing), lateral = atan(|g x u|)
//             hard (any sample, like the MPPI critic's per-segment midpoint): along > uphill_max,
//               -along > downhill_max, lateral > lateral_max, costmap >= lethal_cost
//             soft (mean gradient of the known samples of each <= grade_window piece):
//             len * (1 + w_up ramp(along; soft_fraction*uphill_max .. uphill_max) + w_down ramp(-along;
//                   downhill_free .. downhill_max) + w_lat ramp(lateral; lateral_free .. lateral_max)
//                   + unseen_cost * unknown share + costmap_weight * mean costmap cost / 252)
//             The hard limits apply to every known sample; the soft grade terms need >= min_known_fraction known
//             samples. Unknown terrain costs unseen_cost only (optimistic: the robot will see it on the way).
//   state     (cell, travel direction of the last move); a direction change costs turn_cost per rad, plus hairpin_cost for
//             a change > 90 deg (so switchback legs stay long).
//   heuristic exact 2D cost-to-go: a backward Dijkstra from the goal over the same edges (turns ignored). It is
//             consistent, and an unreachable start is detected before the 3D search starts.
//   start     within start_clear_radius of the start the costmap and the grade limits do not block (a hard
//             violation costs start_violation_cost per m instead), so the robot can always leave where it stands.
//   goal      any cell within goal_tolerance (seeded with its distance to the goal); goal cell lethal and no free
//             cell within the tolerance -> kGoalOccupied.
//   fallback  no path with uphill_max -> one more search with fallback_uphill_max_deg (if > uphill_max).
// Output: lattice nodes -> any-angle shortcuts (a straight segment replaces a run of nodes if it passes the same hard
// checks and costs at most (1 + shortcut_slack) x the run) -> densified to path_resolution, yaw = travel direction,
// last pose = goal yaw.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace masqiller_slope_planner
{

/// Persistent, world-anchored gradient memory (rows = y, cols = x, NaN = unknown). The elevation mapper only
/// publishes a robot-centred 8 x 8 m window; the planner keeps everything it has seen (latest value per cell).
class GradeMemory
{
public:
  void configure(double res, double size_m);
  /// Scattered cell centres in the planning frame. If the batch does not fit, the grid is re-centred on the batch
  /// (the overlap is kept).
  void integrate(
    const std::vector<float> & x, const std::vector<float> & y, const std::vector<float> & gx,
    const std::vector<float> & gy);
  /// Nearest-cell gradient; false outside or unknown. estimated (optional): the value was filled by fillUnknown().
  bool lookup(double x, double y, float & gx, float & gy, bool * estimated = nullptr) const;
  /// Estimate unknown cells from the terrain seen around them: an unknown cell whose (2 radius_m)^2 box holds at
  /// least min_share known cells gets their mean gradient, flagged as estimated. Why (gate p2, 12 Dec): the front-only
  /// camera leaves the ground beside / behind the robot unseen; planned through at the unseen cost only, routes went
  /// straight up an unseen 9-12 deg hillside (the seen ground around it was 6-8 deg) and the rover stalled at the
  /// start. Estimated cells take the hard limits and soft grade costs, and still pay the unseen cost. Call on a copy.
  /// Returns the number of cells filled.
  std::size_t fillUnknown(double radius_m, double min_share);
  /// Unknown cells within radius_m of (cx, cy) get the gradient (gx, gy), flagged as estimated: the ground under and
  /// around the robot from its own attitude (the front camera never sees it). Call before fillUnknown().
  std::size_t fillDisc(double cx, double cy, double radius_m, float gx, float gy);
  void clear();
  std::size_t known() const;
  double resolution() const {return res_;}
  int cells() const {return n_;}

private:
  void recentre(double cx, double cy);
  double res_{0.05};
  int n_{0};
  double ox_{0.0}, oy_{0.0};
  bool anchored_{false};
  std::vector<float> gx_, gy_;
  std::vector<std::uint8_t> est_;   // empty = nothing estimated
};

/// Copy of a Nav2 costmap (Costmap2D layout: index = my * w + mx; 255 = no information).
struct CostView
{
  double ox{0.0}, oy{0.0}, res{0.05};
  int w{0}, h{0};
  std::vector<std::uint8_t> cost;
  /// -1 outside the map.
  int at(double x, double y) const;
};

struct PlannerParams
{
  double lattice_res{0.1};
  // travel directions = primitive moves (dx, dy) with max(|dx|, |dy|) <= lattice_reach cells: 2 -> 16 directions
  // (steepest non-contour move 63.4 deg off the fall line: a 2 deg limit climbs planes up to 4.5 deg),
  // 3 -> 32 (71.6 deg: 6.3 deg), 4 -> 48 (76.0 deg: 8.2 deg)
  int lattice_reach{3};
  double sample_step{0.05};
  double grade_window{0.45};             // m: longer segments are graded piecewise (robot-length pieces)
  double search_margin{6.0};             // m around the start/goal box (clipped to the costmap); <= 0: whole map
  int threads{4};                        // edge evaluation
  // along-track grade limits (deg)
  double uphill_max_deg{2.0};
  double fallback_uphill_max_deg{0.0};   // 0 = no second search
  double uphill_soft_fraction{0.5};
  double downhill_free_deg{2.5};
  double downhill_max_deg{10.6};
  double lateral_free_deg{15.0};
  double lateral_max_deg{20.0};
  // soft cost weights (x length at the top of each band)
  double uphill_weight{4.0};
  double downhill_weight{2.0};
  double lateral_weight{1.0};
  double unseen_cost{0.5};
  double min_known_fraction{0.5};
  double costmap_weight{1.0};
  int lethal_cost{253};                  // >= this (and != 255) blocks: 253 = inscribed
  bool allow_unknown{true};              // costmap 255 traversable
  double turn_cost{0.02};                // per rad of travel-direction change (m-equivalent)
  double hairpin_cost{0.5};              // extra for a change > 90 deg
  double start_clear_radius{0.35};
  double start_violation_cost{20.0};
  double goal_tolerance{0.25};
  double max_planning_time{1.5};         // s, whole plan (both searches)
  std::size_t max_expansions{4000000};
  bool shortcut{true};
  double shortcut_slack{0.02};
  int shortcut_window{60};
  double path_resolution{0.05};
  double hysteresis{0.0};                // 0..0.5: cost discount on edges along the previous path (same goal)
  double hysteresis_radius{0.15};
};

struct Pose2
{
  double x{0.0}, y{0.0}, yaw{0.0};
};

enum class Status { kOk, kStartOutside, kGoalOutside, kGoalOccupied, kNoPath, kTimeout, kCancelled };
const char * statusName(Status s);

struct SegmentEval
{
  bool valid{false};
  double cost{0.0};
  double len{0.0};
  double along_deg{0.0};   // steepest climb of any known sample (> 0 climbing)
  double lateral_deg{0.0};  // steepest cross-slope of any known sample
  double known{0.0};       // share of samples with a known gradient
  bool graded{false};      // known >= min_known_fraction: grade limits applied
};

struct PlanResult
{
  Status status{Status::kNoPath};
  std::vector<Pose2> path;                            // densified
  std::vector<std::pair<double, double>> nodes;       // after shortcutting (corner points)
  double cost{0.0}, length{0.0};
  double max_uphill_deg{0.0}, max_downhill_deg{0.0}, max_lateral_deg{0.0};   // final path outside the start zone,
                                                                              // per path_resolution step
  double unknown_share{0.0};                          // of the path length
  int hairpins{0};
  bool used_fallback{false};
  double uphill_limit_deg{0.0};                       // the limit of the search that produced the path
  std::size_t expansions{0};
  double ms_edges{0.0}, ms_heuristic{0.0}, ms_search{0.0}, ms_total{0.0};
  std::string message;
};

class LatticePlanner
{
public:
  explicit LatticePlanner(const PlannerParams & p = PlannerParams()) : p_(p) {}
  const PlannerParams & params() const {return p_;}
  void setParams(const PlannerParams & p) {p_ = p;}

  PlanResult plan(
    const GradeMemory & grades, const CostView & costmap, const Pose2 & start, const Pose2 & goal,
    const std::vector<std::pair<double, double>> * prev_path = nullptr,
    const std::function<bool()> & cancelled = nullptr) const;

  /// Straight segment a -> b under limits p (start = robot position for the start-clear zone).
  static SegmentEval evalSegment(
    const PlannerParams & p, const GradeMemory & grades, const CostView & costmap, double ax, double ay, double bx,
    double by, double sx, double sy);

private:
  PlanResult search(
    const PlannerParams & p, const GradeMemory & grades, const CostView & costmap, const Pose2 & start,
    const Pose2 & goal, const std::vector<std::pair<double, double>> * prev_path,
    const std::function<bool()> & cancelled, double deadline_s) const;
  PlannerParams p_;
};

}  // namespace masqiller_slope_planner
