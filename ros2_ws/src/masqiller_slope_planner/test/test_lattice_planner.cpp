// Unit tests of the direction-aware lattice search (no ROS).
//   tilted plane, straight line too steep -> switchback path, along-track uphill <= limit everywhere
//   flat -> near-straight; lethal wall / impassable ridge -> failure; goal in lethal -> goal occupied;
//   strict limit impossible -> fallback limit; 20 x 20 m bumpy slope -> plan time; unseen band -> estimated grade;
//   unseen ground around the robot -> its attitude plane.
// Optional: RUBICON_GRAD=<file> (written by ~/swerve_metrics/masqiller_tests/planning/slope_limits/
// rubicon_planner_offline.py) runs the Rubicon gate legs on the world heightmap.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include "masqiller_slope_planner/lattice_planner.hpp"

using masqiller_slope_planner::CostView;
using masqiller_slope_planner::GradeMemory;
using masqiller_slope_planner::LatticePlanner;
using masqiller_slope_planner::PlannerParams;
using masqiller_slope_planner::PlanResult;
using masqiller_slope_planner::Pose2;
using masqiller_slope_planner::Status;

namespace
{
double tand(double d) {return std::tan(d * M_PI / 180.0);}
double deg(double r) {return r * 180.0 / M_PI;}

CostView freeMap(double size_m, double res = 0.05)
{
  CostView c;
  c.res = res;
  c.w = c.h = static_cast<int>(std::lround(size_m / res));
  c.cost.assign(static_cast<std::size_t>(c.w) * c.h, 0);
  return c;
}

void setCost(CostView & c, double x0, double x1, double y0, double y1, std::uint8_t v)
{
  for (int j = 0; j < c.h; ++j) {
    for (int i = 0; i < c.w; ++i) {
      const double x = c.ox + (i + 0.5) * c.res, y = c.oy + (j + 0.5) * c.res;
      if (x >= x0 && x < x1 && y >= y0 && y < y1) {
        c.cost[static_cast<std::size_t>(j) * c.w + i] = v;
      }
    }
  }
}

GradeMemory gradeField(double size_m, const std::function<void(double, double, float &, float &)> & f)
{
  GradeMemory m;
  m.configure(0.05, size_m + 2.0);
  std::vector<float> xs, ys, gxs, gys;
  const int n = static_cast<int>(std::lround(size_m / 0.05));
  for (int j = 0; j < n; ++j) {
    for (int i = 0; i < n; ++i) {
      const double x = (i + 0.5) * 0.05, y = (j + 0.5) * 0.05;
      float gx, gy;
      f(x, y, gx, gy);
      xs.push_back(static_cast<float>(x));
      ys.push_back(static_cast<float>(y));
      gxs.push_back(gx);
      gys.push_back(gy);
    }
  }
  m.integrate(xs, ys, gxs, gys);
  return m;
}

/// max along-track uphill / downhill / lateral (deg) over the path's steps, with the true field.
void pathGrades(
  const PlanResult & r, const std::function<void(double, double, float &, float &)> & f, double & up, double & down,
  double & lat)
{
  up = down = lat = 0.0;
  for (std::size_t i = 0; i + 1 < r.path.size(); ++i) {
    const double dx = r.path[i + 1].x - r.path[i].x, dy = r.path[i + 1].y - r.path[i].y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-6) {
      continue;
    }
    float gx, gy;
    f(0.5 * (r.path[i].x + r.path[i + 1].x), 0.5 * (r.path[i].y + r.path[i + 1].y), gx, gy);
    const double along = deg(std::atan((gx * dx + gy * dy) / len));
    up = std::max(up, along);
    down = std::max(down, -along);
    lat = std::max(lat, deg(std::atan(std::fabs(gx * dy - gy * dx) / len)));
  }
}

PlannerParams eta297()
{
  PlannerParams p;           // defaults = the eta 0.297 overlay: uphill 2.0 (soft from 1.0), downhill 2.5/10.6
  p.max_planning_time = 5.0;   // unit tests run unoptimised neighbours in parallel: generous
  return p;
}
}  // namespace

TEST(Lattice, SwitchbacksUpATooSteepPlane) {
  // 12 x 12 m plane rising 6 deg towards +y; the straight line (6, 2) -> (6, 9) climbs 6 deg (limit 2)
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(6.0));};
  const auto mem = gradeField(12.0, f);
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{6.0, 2.0, 0.0}, Pose2{6.0, 9.0, M_PI / 2});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  double up, down, lat;
  pathGrades(r, f, up, down, lat);
  std::printf("switchback: %.2f m (straight 7.0), %zu corners, %d hairpins, max up %.2f (planner %.2f) lat %.2f deg, "
    "%.1f ms, %zu expansions\n", r.length, r.nodes.size(), r.hairpins, up, r.max_uphill_deg, lat, r.ms_total,
    r.expansions);
  EXPECT_LE(up, 2.0 + 1e-3);
  EXPECT_LE(r.max_uphill_deg, 2.0 + 1e-3);
  EXPECT_GE(r.hairpins, 1);
  EXPECT_GE(r.length, 7.0 * tand(6.0) / tand(2.0) * 0.99);   // the climb needs >= 21 m at 2 deg
  EXPECT_NEAR(r.path.back().x, 6.0, 1e-6);
  EXPECT_NEAR(r.path.back().y, 9.0, 1e-6);
  EXPECT_NEAR(r.path.back().yaw, M_PI / 2, 1e-6);
  EXPECT_FALSE(r.used_fallback);
}

TEST(Lattice, DescendsTheSamePlaneDirectlyWithinTheDownhillLimit) {
  // downhill 6 deg < max 10.6 (soft above 2.5): allowed, mostly direct
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(6.0));};
  const auto mem = gradeField(12.0, f);
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{6.0, 9.0, 0.0}, Pose2{6.0, 2.0, 0.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  double up, down, lat;
  pathGrades(r, f, up, down, lat);
  EXPECT_LE(up, 1e-6);
  EXPECT_LE(down, 6.0 + 1e-3);
  EXPECT_LT(r.length, 7.0 * 2.0);
}

TEST(Lattice, NearTheGoalTheApproachIsDirect) {
  // 0.2 m below a goal on a 6 deg plane (head-on climb beyond the limit): no lattice loop around the goal
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(6.0));};
  const auto mem = gradeField(12.0, f);
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{6.03, 2.02, 0.0}, Pose2{6.0, 2.2, 1.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  EXPECT_NEAR(r.length, std::hypot(0.03, 0.18), 1e-6);
  EXPECT_EQ(r.hairpins, 0);
  EXPECT_NEAR(r.path.back().yaw, 1.0, 1e-9);
}

TEST(Lattice, FlatIsNearStraight) {
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = 0.0f;};
  const auto mem = gradeField(12.0, f);
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{2.0, 2.0, 0.0}, Pose2{9.0, 7.0, 0.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  const double straight = std::hypot(7.0, 5.0);
  std::printf("flat: %.3f m (straight %.3f), %zu corners, %.1f ms\n", r.length, straight, r.nodes.size(), r.ms_total);
  EXPECT_LE(r.length, straight * 1.02);
  EXPECT_EQ(r.hairpins, 0);
  EXPECT_LE(r.nodes.size(), 4u);
  // densified at path_resolution
  for (std::size_t i = 0; i + 1 < r.path.size(); ++i) {
    EXPECT_LE(std::hypot(r.path[i + 1].x - r.path[i].x, r.path[i + 1].y - r.path[i].y), 0.05 + 1e-6);
  }
}

TEST(Lattice, LethalWallBlocks) {
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = 0.0f;};
  const auto mem = gradeField(12.0, f);
  auto cm = freeMap(12.0);
  setCost(cm, 0.0, 12.0, 5.5, 6.0, 254);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{6.0, 2.0, 0.0}, Pose2{6.0, 9.0, 0.0});
  EXPECT_EQ(r.status, Status::kNoPath);
  EXPECT_LT(r.ms_total, 2000.0);
  // a gap in the wall -> path through it, never through cost >= 253
  setCost(cm, 1.0, 2.0, 5.5, 6.0, 0);
  const auto r2 = pl.plan(mem, cm, Pose2{6.0, 2.0, 0.0}, Pose2{6.0, 9.0, 0.0});
  ASSERT_EQ(r2.status, Status::kOk) << r2.message;
  for (const auto & q : r2.path) {
    EXPECT_LT(cm.at(q.x, q.y), 253);
  }
}

TEST(Lattice, ImpassableRidgeBlocks) {
  // a 30 deg band across the map: too steep to climb or descend along the track, and too steep (lateral 30 > 20)
  // to cross diagonally
  auto f = [](double, double y, float & gx, float & gy) {
      gx = 0.0f;
      gy = static_cast<float>((y > 5.5 && y < 6.5) ? tand(30.0) : 0.0);
    };
  const auto mem = gradeField(12.0, f);
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{6.0, 2.0, 0.0}, Pose2{6.0, 9.0, 0.0});
  EXPECT_EQ(r.status, Status::kNoPath) << r.message;
  // descending it is fine for the ideal (no motor limit, downhill 35) robot? no: lateral still caps diagonals, but a
  // head-on descent at 30 < downhill max 35 passes
  PlannerParams q = eta297();
  q.downhill_max_deg = 35.0;
  LatticePlanner pl2(q);
  const auto r2 = pl2.plan(mem, cm, Pose2{6.0, 9.0, 0.0}, Pose2{6.0, 2.0, 0.0});
  EXPECT_EQ(r2.status, Status::kOk) << r2.message;
}

TEST(Lattice, GoalInLethalIsGoalOccupied) {
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = 0.0f;};
  const auto mem = gradeField(12.0, f);
  auto cm = freeMap(12.0);
  setCost(cm, 8.0, 10.0, 8.0, 10.0, 254);
  LatticePlanner pl(eta297());
  EXPECT_EQ(pl.plan(mem, cm, Pose2{2.0, 2.0, 0.0}, Pose2{9.0, 9.0, 0.0}).status, Status::kGoalOccupied);
  // goal just inside a lethal edge (within the tolerance of free cells): planned to the nearest free cell
  const auto r = pl.plan(mem, cm, Pose2{2.0, 2.0, 0.0}, Pose2{8.1, 9.0, 0.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  EXPECT_LT(cm.at(r.path.back().x, r.path.back().y), 253);
  EXPECT_LT(std::hypot(r.path.back().x - 8.1, r.path.back().y - 9.0), 0.25 + 0.08);
  EXPECT_EQ(pl.plan(mem, cm, Pose2{2.0, 2.0, 0.0}, Pose2{20.0, 9.0, 0.0}).status, Status::kGoalOutside);
  EXPECT_EQ(pl.plan(mem, cm, Pose2{-1.0, 2.0, 0.0}, Pose2{9.0, 9.0, 0.0}).status, Status::kStartOutside);
}

TEST(Lattice, StartInLethalOrOnAForbiddenGradeCanLeave) {
  // the robot stands in a lethal blob (e.g. the terrain layer marked its own cells) on a 4 deg patch
  auto f = [](double x, double y, float & gx, float & gy) {
      gx = 0.0f;
      gy = static_cast<float>(std::hypot(x - 2.0, y - 2.0) < 0.3 ? tand(4.0) : 0.0);
    };
  const auto mem = gradeField(12.0, f);
  auto cm = freeMap(12.0);
  setCost(cm, 1.8, 2.2, 1.8, 2.2, 254);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(mem, cm, Pose2{2.0, 2.0, 0.0}, Pose2{2.0, 8.0, 0.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  EXPECT_LT(r.length, 6.6);
}

TEST(Lattice, FallbackLimitWhenTheStrictOneHasNoRoute) {
  // a one-lattice-cell lane (x 6.0..6.1) up a 2.3 deg plane: no room to zig-zag, 2.3 > strict 2.0, < fallback 2.5
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(2.3));};
  const auto mem = gradeField(12.0, f);
  auto cm = freeMap(12.0);
  setCost(cm, 0.0, 6.0, 0.0, 12.0, 254);
  setCost(cm, 6.1, 12.0, 0.0, 12.0, 254);
  PlannerParams p = eta297();
  LatticePlanner strict(p);
  EXPECT_EQ(strict.plan(mem, cm, Pose2{6.05, 2.05, 0.0}, Pose2{6.05, 8.05, 0.0}).status, Status::kNoPath);
  p.fallback_uphill_max_deg = 2.5;
  LatticePlanner fb(p);
  const auto r = fb.plan(mem, cm, Pose2{6.05, 2.05, 0.0}, Pose2{6.05, 8.05, 0.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  EXPECT_TRUE(r.used_fallback);
  EXPECT_NEAR(r.uphill_limit_deg, 2.5, 1e-9);
}

TEST(Lattice, UnknownTerrainIsPlannedThroughAtTheUnseenCost) {
  GradeMemory empty;
  empty.configure(0.05, 14.0);
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const auto r = pl.plan(empty, cm, Pose2{2.0, 2.0, 0.0}, Pose2{9.0, 7.0, 0.0});
  ASSERT_EQ(r.status, Status::kOk) << r.message;
  EXPECT_NEAR(r.unknown_share, 1.0, 1e-6);
  EXPECT_LE(r.length, std::hypot(7.0, 5.0) * 1.02);
}

TEST(Lattice, UnseenGroundIsEstimatedFromTheSeenGroundAround) {
  // 6 deg plane (+y) seen everywhere except the band y 3..5.5 (as beside / behind the front-only camera). Without
  // the fill the route runs straight up the unseen band (unseen cost only); with fillUnknown the band takes the
  // grade of the ground seen around it and is switchbacked like the rest (gate p2, 12 Dec).
  auto truth = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(6.0));};
  auto seen = [](double, double y, float & gx, float & gy) {
      const bool band = y >= 3.0 && y < 5.5;
      gx = band ? NAN : 0.0f;
      gy = band ? NAN : static_cast<float>(tand(6.0));
    };
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const Pose2 s{6.0, 2.0, 0.0}, g{6.0, 7.0, M_PI / 2};
  const auto raw = gradeField(12.0, seen);
  const auto r0 = pl.plan(raw, cm, s, g);
  ASSERT_EQ(r0.status, Status::kOk) << r0.message;
  double up0, down0, lat0;
  pathGrades(r0, truth, up0, down0, lat0);
  auto filled = raw;
  const std::size_t nf = filled.fillUnknown(1.5, 0.05);
  float gx, gy;
  bool est = false;
  ASSERT_TRUE(filled.lookup(6.0, 4.25, gx, gy, &est));
  EXPECT_TRUE(est);
  EXPECT_NEAR(gy, tand(6.0), 1e-4);
  ASSERT_TRUE(filled.lookup(6.0, 2.0, gx, gy, &est));
  EXPECT_FALSE(est);
  EXPECT_FALSE(raw.lookup(6.0, 4.25, gx, gy));
  const auto r1 = pl.plan(filled, cm, s, g);
  ASSERT_EQ(r1.status, Status::kOk) << r1.message;
  double up1, down1, lat1;
  pathGrades(r1, truth, up1, down1, lat1);
  std::printf("unseen band: no fill %.2f m, max up %.2f deg; fill (%zu cells) %.2f m, max up %.2f deg, unknown %.0f%%\n",
    r0.length, up0, nf, r1.length, up1, 100.0 * r1.unknown_share);
  EXPECT_GT(up0, 4.0);   // documents the failure mode the fill removes
  EXPECT_GT(nf, 0u);
  EXPECT_LE(up1, 2.0 + 1e-3);
  EXPECT_GT(r1.unknown_share, 0.2);   // estimated ground still counts as unseen
}

TEST(Lattice, UnseenGroundAroundTheRobotTakesItsAttitudePlane) {
  // nothing seen (front camera facing away); the robot stands on a 6 deg plane (+y). fillDisc with its attitude
  // gradient: the plan leaves along the contour, not up the fall line (gate p3 goal-3 spot, 12 Dec)
  auto truth = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(6.0));};
  GradeMemory mem;
  mem.configure(0.05, 14.0);
  mem.integrate({0.0f, 12.0f}, {0.0f, 12.0f}, {NAN, NAN}, {NAN, NAN});   // anchor the grid, nothing known
  const auto cm = freeMap(12.0);
  LatticePlanner pl(eta297());
  const Pose2 s{6.0, 6.0, 0.0}, g{6.0, 9.0, M_PI / 2};
  auto firstMetreUp = [&](const PlanResult & r) {
      double up = 0.0;
      for (std::size_t i = 0; i + 1 < r.path.size(); ++i) {
        const double mx = 0.5 * (r.path[i].x + r.path[i + 1].x), my = 0.5 * (r.path[i].y + r.path[i + 1].y);
        const double d = std::hypot(mx - s.x, my - s.y);
        const double dx = r.path[i + 1].x - r.path[i].x, dy = r.path[i + 1].y - r.path[i].y;
        const double len = std::hypot(dx, dy);
        if (d < 0.4 || d > 0.75 || len < 1e-6) {
          continue;
        }
        float gx, gy;
        truth(mx, my, gx, gy);
        up = std::max(up, deg(std::atan((gx * dx + gy * dy) / len)));
      }
      return up;
    };
  const auto r0 = pl.plan(mem, cm, s, g);
  ASSERT_EQ(r0.status, Status::kOk) << r0.message;
  auto filled = mem;
  const std::size_t nf = filled.fillDisc(s.x, s.y, 0.8, 0.0f, static_cast<float>(tand(6.0)));
  float gx, gy;
  bool est = false;
  ASSERT_TRUE(filled.lookup(6.5, 6.3, gx, gy, &est));
  EXPECT_TRUE(est);
  EXPECT_FALSE(filled.lookup(6.0, 7.0, gx, gy));
  const auto r1 = pl.plan(filled, cm, s, g);
  ASSERT_EQ(r1.status, Status::kOk) << r1.message;
  const double up0 = firstMetreUp(r0), up1 = firstMetreUp(r1);
  std::printf("attitude disc (%zu cells): leaving the start zone climbs %.2f deg without, %.2f deg with\n", nf, up0,
    up1);
  EXPECT_GT(up0, 4.0);
  EXPECT_LE(up1, 2.0 + 1e-3);
}

TEST(Lattice, PlanTime20mBumpySlope) {
  // the Nav2 global costmap size (20 x 20 m @ 0.05): 5 deg base slope + 0.1 m bumps; diagonal 18 m leg
  auto f = [](double x, double y, float & gx, float & gy) {
      gx = static_cast<float>(0.1 * 1.2 * std::cos(1.2 * x) * std::sin(0.9 * y));
      gy = static_cast<float>(tand(5.0) + 0.1 * 0.9 * std::sin(1.2 * x) * std::cos(0.9 * y));
    };
  const auto mem = gradeField(20.0, f);
  const auto cm = freeMap(20.0);
  PlannerParams p = eta297();
  p.max_planning_time = 10.0;
  p.search_margin = 0.0;       // whole 20 x 20 m map
  LatticePlanner pl(p);
  for (int k = 0; k < 2; ++k) {
    const auto r = pl.plan(mem, cm, Pose2{3.0, 3.0, 0.0}, Pose2{16.0, 15.0, 0.0});
    std::printf("bumpy 20 m: %s %.2f m, %d hairpins, %.1f ms (edges %.1f, h %.1f, search %.1f), %zu exp\n",
      masqiller_slope_planner::statusName(r.status), r.length, r.hairpins, r.ms_total, r.ms_edges, r.ms_heuristic,
      r.ms_search, r.expansions);
    EXPECT_EQ(r.status, Status::kOk);
    EXPECT_LT(r.ms_total, 2000.0);
    if (r.status == Status::kOk) {
      double up, down, lat;
      pathGrades(r, f, up, down, lat);
      // the planner sees the nearest 5 cm cell; the true field at the step midpoints may differ slightly
      EXPECT_LE(up, 2.0 + 0.2);
    }
  }
}

TEST(Lattice, HysteresisKeepsThePreviousRoute) {
  // symmetric switchback problem: two mirror-image routes cost the same; with the previous path the replan from a
  // point on it must follow it (same first corner side)
  auto f = [](double, double, float & gx, float & gy) {gx = 0.0f; gy = static_cast<float>(tand(4.0));};
  const auto mem = gradeField(12.0, f);
  const auto cm = freeMap(12.0);
  PlannerParams p = eta297();
  p.hysteresis = 0.1;
  LatticePlanner pl(p);
  const auto r1 = pl.plan(mem, cm, Pose2{6.0, 2.0, 0.0}, Pose2{6.0, 6.0, 0.0});
  ASSERT_EQ(r1.status, Status::kOk);
  std::vector<std::pair<double, double>> prev;
  for (const auto & q : r1.path) {
    prev.emplace_back(q.x, q.y);
  }
  const auto & mid = r1.path[r1.path.size() / 3];
  const auto r2 = pl.plan(mem, cm, Pose2{mid.x, mid.y, 0.0}, Pose2{6.0, 6.0, 0.0}, &prev);
  ASSERT_EQ(r2.status, Status::kOk);
  // every point of the replan lies near the old path
  double worst = 0.0;
  for (const auto & q : r2.path) {
    double best = 1e9;
    for (const auto & o : prev) {
      best = std::min(best, std::hypot(q.x - o.first, q.y - o.second));
    }
    worst = std::max(worst, best);
  }
  std::printf("hysteresis: replan max deviation from the previous path %.3f m\n", worst);
  EXPECT_LT(worst, 0.3);
}

TEST(Lattice, RubiconOffline) {
  // file: int32 w h; float64 ox oy res; then w*h float32 gx, w*h float32 gy (rows = y); then the legs: int32 n,
  // n x (sx sy gx gy) float64. Cost map: free (rocks are not in the heightmap).
  const char * fn = std::getenv("RUBICON_GRAD");
  if (!fn) {
    GTEST_SKIP() << "RUBICON_GRAD not set";
  }
  std::ifstream in(fn, std::ios::binary);
  ASSERT_TRUE(in.good());
  std::int32_t w, h, nl;
  double ox, oy, res;
  in.read(reinterpret_cast<char *>(&w), 4);
  in.read(reinterpret_cast<char *>(&h), 4);
  in.read(reinterpret_cast<char *>(&ox), 8);
  in.read(reinterpret_cast<char *>(&oy), 8);
  in.read(reinterpret_cast<char *>(&res), 8);
  std::vector<float> gx(static_cast<std::size_t>(w) * h), gy(gx.size());
  in.read(reinterpret_cast<char *>(gx.data()), gx.size() * 4);
  in.read(reinterpret_cast<char *>(gy.data()), gy.size() * 4);
  in.read(reinterpret_cast<char *>(&nl), 4);
  std::vector<double> legs(4 * nl);
  in.read(reinterpret_cast<char *>(legs.data()), legs.size() * 8);
  ASSERT_TRUE(in.good());
  std::vector<float> xs, ys;
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) {
      xs.push_back(static_cast<float>(ox + (i + 0.5) * res));
      ys.push_back(static_cast<float>(oy + (j + 0.5) * res));
    }
  }
  GradeMemory mem;
  mem.configure(res, std::max(w, h) * res + 2.0);
  mem.integrate(xs, ys, gx, gy);
  CostView cm;
  cm.ox = ox;
  cm.oy = oy;
  cm.res = res;
  cm.w = w;
  cm.h = h;
  cm.cost.assign(static_cast<std::size_t>(w) * h, 0);
  PlannerParams p;   // eta 0.297 overlay values
  const char * up = std::getenv("RUBICON_UPHILL");
  if (up) {
    p.uphill_max_deg = std::atof(up);
  }
  const char * fb = std::getenv("RUBICON_FALLBACK");
  if (fb) {
    p.fallback_uphill_max_deg = std::atof(fb);
  }
  // RUBICON_PARAMS="uphill_weight=2,lattice_reach=4,..." (a few keys) for parameter studies
  if (const char * kv = std::getenv("RUBICON_PARAMS")) {
    std::string all(kv);
    std::size_t pos = 0;
    while (pos < all.size()) {
      const std::size_t e = all.find(',', pos);
      const std::string item = all.substr(pos, e == std::string::npos ? std::string::npos : e - pos);
      pos = e == std::string::npos ? all.size() : e + 1;
      const std::size_t eq = item.find('=');
      if (eq == std::string::npos) {
        continue;
      }
      const std::string k = item.substr(0, eq);
      const double v = std::atof(item.substr(eq + 1).c_str());
      if (k == "uphill_weight") {p.uphill_weight = v;}
      if (k == "downhill_weight") {p.downhill_weight = v;}
      if (k == "uphill_soft_fraction") {p.uphill_soft_fraction = v;}
      if (k == "lattice_reach") {p.lattice_reach = static_cast<int>(v);}
      if (k == "hairpin_cost") {p.hairpin_cost = v;}
      if (k == "turn_cost") {p.turn_cost = v;}
      if (k == "downhill_free_deg") {p.downhill_free_deg = v;}
      if (k == "downhill_max_deg") {p.downhill_max_deg = v;}
      if (k == "search_margin") {p.search_margin = v;}
      if (k == "sample_step") {p.sample_step = v;}
    }
  }
  LatticePlanner pl(p);
  int ok = 0;
  for (int k = 0; k < nl; ++k) {
    const double sx = legs[4 * k], sy = legs[4 * k + 1], gxx = legs[4 * k + 2], gyy = legs[4 * k + 3];
    const auto r = pl.plan(mem, cm, Pose2{sx, sy, 0.0}, Pose2{gxx, gyy, 0.0});
    const double straight = std::hypot(gxx - sx, gyy - sy);
    std::printf("RUBICON leg %d (%.1f, %.1f) -> (%.1f, %.1f): %s%s len %.2f (x%.2f), %d hairpins, max up %.2f down "
      "%.2f lat %.2f, %.0f ms (edges %.0f h %.0f search %.0f) %zu exp %s\n", k + 1, sx, sy, gxx, gyy,
      masqiller_slope_planner::statusName(r.status), r.used_fallback ? " FALLBACK" : "", r.length,
      r.length / straight, r.hairpins, r.max_uphill_deg, r.max_downhill_deg, r.max_lateral_deg, r.ms_total,
      r.ms_edges, r.ms_heuristic, r.ms_search, r.expansions, r.message.c_str());
    ok += r.status == Status::kOk;
    EXPECT_LT(r.ms_total, 2000.0);
  }
  std::printf("RUBICON %d/%d legs planned (uphill %.1f, fallback %.1f)\n", ok, nl, p.uphill_max_deg,
    p.fallback_uphill_max_deg);
}
