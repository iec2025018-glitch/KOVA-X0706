#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "masqiller_slope_critic/slope_model.hpp"

using masqiller_slope_critic::evalSegment;
using masqiller_slope_critic::GradeGrid;
using masqiller_slope_critic::interp;
using masqiller_slope_critic::scoreTrajectories;
using masqiller_slope_critic::SlopeLimits;

namespace
{
double tand(double d) {return std::tan(d * M_PI / 180.0);}

// eta 0.297 design limits (motor_slope_limits.py --write-v2): uphill 2.9/2.6/2.0 @ 0/0.1/0.3 m/s
SlopeLimits lim297() {return SlopeLimits();}

// plane rising along +x with the given grade, cells over [-2, 2]^2
GradeGrid plane(double grade_deg, double dir_deg = 0.0)
{
  std::vector<float> x, y, gx, gy;
  const double g = tand(grade_deg);
  for (double yy = -2.0; yy <= 2.0 + 1e-9; yy += 0.05) {
    for (double xx = -2.0; xx <= 2.0 + 1e-9; xx += 0.05) {
      x.push_back(xx);
      y.push_back(yy);
      gx.push_back(g * std::cos(dir_deg * M_PI / 180.0));
      gy.push_back(g * std::sin(dir_deg * M_PI / 180.0));
    }
  }
  return GradeGrid::fromCells(x, y, gx, gy, 0.05);
}

// straight trajectories: one row per (vx, vy) in the world frame, T steps of dt from the origin
void straight(const std::vector<std::pair<float, float>> & v, int T, float dt, Eigen::ArrayXXf & x,
  Eigen::ArrayXXf & y)
{
  x.resize(v.size(), T);
  y.resize(v.size(), T);
  for (size_t b = 0; b < v.size(); ++b) {
    for (int t = 0; t < T; ++t) {
      x(b, t) = v[b].first * dt * (t + 1);
      y(b, t) = v[b].second * dt * (t + 1);
    }
  }
}
}  // namespace

TEST(Model, Interp) {
  const std::vector<double> xs{0.0, 0.1, 0.3}, ys{2.9, 2.6, 2.0};
  EXPECT_NEAR(interp(-1.0, xs, ys), 2.9, 1e-12);
  EXPECT_NEAR(interp(0.2, xs, ys), 2.3, 1e-12);
  EXPECT_NEAR(interp(0.5, xs, ys), 2.0, 1e-12);
}

TEST(Model, UphillIsSpeedDependent) {
  const auto L = lim297();
  const float g = static_cast<float>(tand(2.4));
  // 2.4 deg straight up: allowed at 0.1 m/s (limit 2.6), forbidden at 0.3 m/s (limit 2.0)
  auto slow = evalSegment(L, g, 0.0f, 0.02f, 0.0f, 0.2f);
  auto fast = evalSegment(L, g, 0.0f, 0.06f, 0.0f, 0.2f);
  EXPECT_TRUE(slow.scored);
  EXPECT_EQ(slow.forbidden, 0u);
  EXPECT_NEAR(slow.along_deg, 2.4, 1e-3);
  EXPECT_NEAR(slow.soft, (2.4 - 1.3) / 1.3, 1e-3);   // soft band 50..100 % of the 2.6 deg limit
  EXPECT_EQ(fast.forbidden, static_cast<unsigned>(masqiller_slope_critic::kUphill));
}

TEST(Model, DescentAndTraverseAreNotMotorLimited) {
  const auto L = lim297();
  // a 10 deg slope: forbidden head-on uphill, allowed downhill (braking 7.6..12 soft band) and sideways
  const float g = static_cast<float>(tand(10.0));
  EXPECT_TRUE(evalSegment(L, g, 0.0f, 0.06f, 0.0f, 0.2f).forbidden & masqiller_slope_critic::kUphill);
  auto down = evalSegment(L, g, 0.0f, -0.06f, 0.0f, 0.2f);
  EXPECT_EQ(down.forbidden, 0u);
  EXPECT_NEAR(down.along_deg, -10.0, 1e-3);
  EXPECT_NEAR(down.soft, (10.0 - 7.6) / (12.0 - 7.6), 1e-3);
  auto side = evalSegment(L, g, 0.0f, 0.0f, 0.06f, 0.2f);
  EXPECT_EQ(side.forbidden, 0u);
  EXPECT_NEAR(side.along_deg, 0.0, 1e-3);
  EXPECT_NEAR(side.lateral_deg, 10.0, 1e-3);
  EXPECT_FLOAT_EQ(side.soft, 0.0f);
  // too steep to descend (13 > 12) or to traverse (22 > 20 grip)
  EXPECT_TRUE(evalSegment(L, static_cast<float>(tand(13.0)), 0.0f, -0.06f, 0.0f, 0.2f).forbidden &
    masqiller_slope_critic::kDownhill);
  EXPECT_TRUE(evalSegment(L, static_cast<float>(tand(22.0)), 0.0f, 0.0f, 0.06f, 0.2f).forbidden &
    masqiller_slope_critic::kLateral);
}

TEST(Model, DiagonalClimbUsesAlongTrackGrade) {
  const auto L = lim297();
  // 3.6 deg slope crossed 45 deg off the fall line: along-track atan(tan 3.6 cos 45) = 2.55 deg
  const float g = static_cast<float>(tand(3.6));
  auto e = evalSegment(L, g, 0.0f, 0.02f * std::cos(M_PI / 4), 0.02f * std::sin(M_PI / 4), 0.2f);
  EXPECT_NEAR(e.along_deg, 2.546, 2e-3);
  EXPECT_EQ(e.forbidden, 0u);   // 0.1 m/s: limit 2.6
  auto f = evalSegment(L, g, 0.0f, 0.06f * std::cos(M_PI / 4), 0.06f * std::sin(M_PI / 4), 0.2f);
  EXPECT_TRUE(f.forbidden & masqiller_slope_critic::kUphill);   // 0.3 m/s: limit 2.0
}

TEST(Model, UnknownIsNotScored) {
  const auto L = lim297();
  EXPECT_FALSE(evalSegment(L, std::nanf(""), 0.0f, 0.06f, 0.0f, 0.2f).scored);
  EXPECT_FALSE(evalSegment(L, 0.5f, 0.0f, 0.0f, 0.0f, 0.2f).scored);       // standing: no direction
}

TEST(Model, SlowSegmentsSeeTheHoldLimit) {
  auto L = lim297();                                                       // hold 2.9 deg at 0 m/s
  const float g27 = static_cast<float>(tand(2.7)), g31 = static_cast<float>(tand(3.1));
  // 0.02 m/s < min_speed 0.03: scored against the hold limit (12 Dec loophole fix), not skipped
  auto a = evalSegment(L, g27, 0.0f, 0.004f, 0.0f, 0.2f);
  EXPECT_TRUE(a.scored);
  EXPECT_EQ(a.forbidden, 0u);                                              // 2.7 < hold 2.9
  auto b = evalSegment(L, g31, 0.0f, 0.004f, 0.0f, 0.2f);
  EXPECT_TRUE(b.forbidden & masqiller_slope_critic::kUphill);              // creeping up 3.1 > hold 2.9
  EXPECT_FALSE(evalSegment(L, g31, 0.0f, 0.0005f, 0.0f, 0.2f).scored);     // < slow_min_dist 1 mm: no direction
  L.score_slow = false;                                                    // old behaviour: slow = not scored
  EXPECT_FALSE(evalSegment(L, g31, 0.0f, 0.004f, 0.0f, 0.2f).scored);
}

TEST(Grid, FromCellsAndLookup) {
  std::vector<float> x{0.0f, 0.05f, 1.0f}, y{0.0f, 0.0f, 0.5f}, gx{0.1f, 0.2f, 0.3f}, gy{-0.1f, -0.2f, -0.3f};
  auto g = GradeGrid::fromCells(x, y, gx, gy, 0.05);
  EXPECT_EQ(g.w, 21);
  EXPECT_EQ(g.h, 11);
  float a, b;
  ASSERT_TRUE(g.lookup(0.051, 0.01, a, b));
  EXPECT_FLOAT_EQ(a, 0.2f);
  EXPECT_FLOAT_EQ(b, -0.2f);
  ASSERT_TRUE(g.lookup(1.0, 0.5, a, b));
  EXPECT_FLOAT_EQ(a, 0.3f);
  EXPECT_FALSE(g.lookup(0.5, 0.25, a, b));    // inside the bounds, no cell: unknown
  EXPECT_FALSE(g.lookup(-1.0, 0.0, a, b));    // outside
  EXPECT_FALSE(GradeGrid().lookup(0.0, 0.0, a, b));
}

TEST(Score, ForbidsHeadOnClimbOnlyAndCountsCauses) {
  // 3 deg plane rising along +x; 30 steps of 0.1 s (the MPPI horizon), segments of 2 steps
  const auto grid = plane(3.0);
  Eigen::ArrayXXf x, y;
  straight({{0.3f, 0.0f}, {0.0f, 0.3f}, {-0.3f, 0.0f}, {0.0f, 0.0f}, {0.09f, 0.0f}}, 30, 0.1f, x, y);
  Eigen::ArrayXf costs = Eigen::ArrayXf::Zero(5);
  const auto st = scoreTrajectories(grid, lim297(), x, y, 0.0f, 0.0f, 0.1f, 2, 20.0f, 10000.0f, costs);
  EXPECT_EQ(st.trajectories, 5u);
  EXPECT_EQ(st.forbidden, 2u);           // straight up at 0.3 m/s (> 2.0) and at 0.09 m/s (> 2.6)
  EXPECT_EQ(st.forbidden_up, 2u);
  EXPECT_NEAR(costs(0), 20.0f + 10000.0f, 1e-2);   // every segment forbidden, soft saturated
  EXPECT_FLOAT_EQ(costs(1), 0.0f);       // across the slope: lateral 3 deg, free
  EXPECT_FLOAT_EQ(costs(2), 0.0f);       // down 3 deg: free (< 7.6)
  EXPECT_FLOAT_EQ(costs(3), 0.0f);       // standing still: not scored
  EXPECT_GT(costs(4), 10000.0f);
}

TEST(Score, PicksTheAdmissibleHeadingOnASteepSlope) {
  // eta 0.6 limits (6.7/6.1/4.9) on an 8 deg slope rising towards +y: climbing is out, traversing and descending ok
  SlopeLimits L;
  L.uphill_max_deg = {6.7, 6.1, 4.9};
  const auto grid = plane(8.0, 90.0);
  Eigen::ArrayXXf x, y;
  straight({{0.0f, 0.2f}, {0.2f, 0.0f}, {0.0f, -0.2f}, {0.14f, 0.14f}}, 30, 0.1f, x, y);
  Eigen::ArrayXf costs = Eigen::ArrayXf::Zero(4);
  scoreTrajectories(grid, L, x, y, 0.0f, 0.0f, 0.1f, 2, 20.0f, 10000.0f, costs);
  EXPECT_GT(costs(0), 10000.0f);         // straight up
  EXPECT_FLOAT_EQ(costs(1), 0.0f);       // along the contour
  EXPECT_NEAR(costs(2), 20.0 * (8.0 - 7.6) / (12.0 - 7.6), 0.05);   // straight down 8 deg: soft band only
  EXPECT_GT(costs(3), 0.0f);             // 45 deg up: along 5.7 deg at 0.2 m/s (limit 5.5) -> forbidden
  EXPECT_GT(costs(3), 10000.0f);
}

TEST(Score, UnknownTerrainAddsNothing) {
  GradeGrid empty;
  Eigen::ArrayXXf x, y;
  straight({{0.3f, 0.0f}}, 30, 0.1f, x, y);
  Eigen::ArrayXf costs = Eigen::ArrayXf::Zero(1);
  const auto st = scoreTrajectories(empty, lim297(), x, y, 0.0f, 0.0f, 0.1f, 2, 20.0f, 10000.0f, costs);
  EXPECT_EQ(st.segments_scored, 0u);
  EXPECT_FLOAT_EQ(costs(0), 0.0f);
}
