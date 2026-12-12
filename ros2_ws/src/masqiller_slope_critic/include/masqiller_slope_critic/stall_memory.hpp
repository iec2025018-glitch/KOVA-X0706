// Stall memory for a torque-limited drive (pure C++ + Eigen, no ROS): unit-testable core of the opt-in
// `stall_memory` part of mppi::critics::MasqillerSlopeCritic (12 Dec 2026, MOTOR_AWARE_NAV_12DEC.md).
//
// Why: the JGB37-520 330 rpm drive climbs only ~2.5-2.8 deg along track. The slope term of the critic judges a
// trajectory from the elevation map, but (a) the map comes from the front camera only, so with a fixed heading the
// cells beside and behind the robot are unknown (not scored), and (b) wheel-scale bumps are below the map's
// 0.35 m median gradient. Gazebo real-motor gate (gate_rubicon1_slope2planner_maw1, goals 4 and 5): MPPI held the
// same translation (0.12, 0.12) m/s for 30-40 s into a 4-7 deg local climb on unknown cells; every wheel stalled
// (load 0.19-0.97 N m vs 0.08-0.09 available) and the motor model keeps a stall in the same direction stalled, so
// nothing changed until the progress checker aborted. MPPI's motion model assumes the command is executed.
//
// What: a command that keeps its direction while the robot does not move is a measured "this way does not work
// here" (the real torque capability, independent of the map). Detection: commanded translation >= min_cmd m/s,
// direction within cone_deg of the candidate's mean, robot within max_move m of where the candidate began, for
// stall_time s, and moved less than move_fraction of the commanded path (a slow approach is no stall) -> record
// (position, world direction). Scoring: a sampled trajectory whose displacement after
// horizon s points within cone_deg of a recorded direction, while the robot is within radius m of that record,
// gets `cost`. Records expire beyond forget_dist m or after ttl s. The robot then tries the best other direction
// (a different steer angle also restarts the stalled wheel in the motor model / on the real motor).
#pragma once

#include <Eigen/Dense>

#include <cstddef>
#include <vector>

namespace masqiller_slope_critic
{

struct StallParams
{
  double min_cmd{0.04};        // m/s commanded translation that counts as "trying to move"
  double stall_time{2.0};      // s without moving (in one direction) before a stall is recorded
  double max_move{0.05};       // m: moving further than this from the candidate start = not a stall
  double move_fraction{0.3};   // and further than this share of the commanded path (slow approaches)
  double cone_deg{35.0};       // half angle: same direction (detection) / blocked direction (scoring)
  double radius{0.35};         // m: a record blocks while the robot is within this distance of it
  double forget_dist{1.0};     // m: a record is dropped when the robot is this far from it
  double ttl{90.0};            // s: and after this age
  double horizon{1.0};         // s: trajectory direction = displacement after this time
  double min_disp{0.03};       // m: shorter displacements (standing still) are not scored
  float cost{2000.0f};
  std::size_t max_records{16};
};

struct StallRecord
{
  double x{0.0}, y{0.0}, dir{0.0}, t{0.0};
};

class StallMemory
{
public:
  explicit StallMemory(const StallParams & p = StallParams()) : p_(p) {}

  /// One control cycle at time t (s): robot pose (x, y, yaw) in the scoring frame, last translation command
  /// (cmd_vx, cmd_vy) in the robot frame (have_cmd false: no fresh command). Returns true when a stall was recorded.
  bool update(double t, double x, double y, double yaw, bool have_cmd, double cmd_vx, double cmd_vy);

  /// Adds `cost` to costs(b) for every trajectory whose direction is blocked here. Returns the number penalised.
  std::size_t score(
    const Eigen::ArrayXXf & x, const Eigen::ArrayXXf & y, float x0, float y0, float model_dt,
    Eigen::ArrayXf & costs) const;

  const std::vector<StallRecord> & records() const {return rec_;}
  const StallParams & params() const {return p_;}
  void clear() {rec_.clear(); cand_ = false;}

private:
  StallParams p_;
  std::vector<StallRecord> rec_;
  bool cand_{false};
  double cx_{0.0}, cy_{0.0}, ct_{0.0}, csx_{0.0}, csy_{0.0};   // candidate start, start time, direction sum
  double cl_{0.0}, clt_{0.0};                                  // commanded path length, last update time
  double rx_{0.0}, ry_{0.0};                                   // last robot position (for scoring proximity)
};

}  // namespace masqiller_slope_critic
