// Unit tests for masqiller_slope_critic::StallMemory (no ROS).
#include <gtest/gtest.h>

#include <cmath>

#include "masqiller_slope_critic/stall_memory.hpp"

using masqiller_slope_critic::StallMemory;
using masqiller_slope_critic::StallParams;

namespace
{
// 3 straight trajectories from (0, 0): +x, +y, -x at 0.1 m per 0.1 s step
void fan(Eigen::ArrayXXf & x, Eigen::ArrayXXf & y)
{
  const int T = 30;
  x = Eigen::ArrayXXf::Zero(4, T);
  y = Eigen::ArrayXXf::Zero(4, T);
  for (int t = 0; t < T; ++t) {
    x(0, t) = 0.03f * (t + 1);
    y(1, t) = 0.03f * (t + 1);
    x(2, t) = -0.03f * (t + 1);
    // row 3: standing still
  }
}
}  // namespace

TEST(Stall, RecordsAStallAfterStallTime) {
  StallMemory m;
  bool rec = false;
  for (int i = 0; i <= 25 && !rec; ++i) {     // 10 Hz, robot at rest, command +x (robot yaw 0)
    rec = m.update(0.1 * i, 0.0, 0.0, 0.0, true, 0.12, 0.0);
    if (i < 20) {
      EXPECT_FALSE(rec) << i;
    }
  }
  ASSERT_TRUE(rec);
  ASSERT_EQ(m.records().size(), 1u);
  EXPECT_NEAR(m.records()[0].dir, 0.0, 1e-6);
}

TEST(Stall, CommandFrameIsRotatedByYaw) {
  StallMemory m;
  for (int i = 0; i <= 21; ++i) {
    m.update(0.1 * i, 1.0, 2.0, M_PI / 2, true, 0.12, 0.12);   // body (1,1) at yaw 90 = world (-1, 1): 135 deg
  }
  ASSERT_EQ(m.records().size(), 1u);
  EXPECT_NEAR(m.records()[0].dir, 3 * M_PI / 4, 1e-6);
}

TEST(Stall, MovingRobotOrChangingCommandIsNoStall) {
  StallMemory m;
  for (int i = 0; i <= 40; ++i) {                 // moving 0.01 m per cycle: leaves max_move after 6 cycles
    EXPECT_FALSE(m.update(0.1 * i, 0.01 * i, 0.0, 0.0, true, 0.12, 0.0));
  }
  StallMemory m2;
  for (int i = 0; i <= 40; ++i) {                 // direction alternates by 90 deg: never the same direction
    EXPECT_FALSE(m2.update(0.1 * i, 0.0, 0.0, 0.0, true, (i % 2) ? 0.12 : 0.0, (i % 2) ? 0.0 : 0.12));
  }
  StallMemory m3;
  for (int i = 0; i <= 40; ++i) {                 // too slow / no fresh command
    EXPECT_FALSE(m3.update(0.1 * i, 0.0, 0.0, 0.0, true, 0.02, 0.0));
    EXPECT_FALSE(m3.update(0.1 * i + 0.05, 0.0, 0.0, 0.0, false, 0.12, 0.0));
  }
  StallMemory m4;
  for (int i = 0; i <= 40; ++i) {                 // slow approach: 0.05 m/s commanded, robot does 0.02 m/s (40 %)
    EXPECT_FALSE(m4.update(0.1 * i, 0.002 * i, 0.0, 0.0, true, 0.05, 0.0));
  }
  EXPECT_TRUE(m4.records().empty());
  EXPECT_TRUE(m.records().empty());
  EXPECT_TRUE(m2.records().empty());
  EXPECT_TRUE(m3.records().empty());
}

TEST(Stall, PenalisesOnlyTheBlockedDirectionNearTheRecord) {
  StallMemory m;
  for (int i = 0; i <= 21; ++i) {
    m.update(0.1 * i, 0.0, 0.0, 0.0, true, 0.12, 0.0);
  }
  Eigen::ArrayXXf x, y;
  fan(x, y);
  Eigen::ArrayXf c = Eigen::ArrayXf::Zero(4);
  EXPECT_EQ(m.score(x, y, 0.0f, 0.0f, 0.1f, c), 1u);
  EXPECT_FLOAT_EQ(c(0), m.params().cost);   // +x blocked
  EXPECT_FLOAT_EQ(c(1), 0.0f);              // +y free (90 deg off)
  EXPECT_FLOAT_EQ(c(2), 0.0f);              // -x free
  EXPECT_FLOAT_EQ(c(3), 0.0f);              // standing still is not scored

  // robot 0.5 m away (beyond radius 0.35): no penalty; 1.2 m away (beyond forget 1.0): record dropped
  m.update(3.0, 0.5, 0.0, 0.0, false, 0.0, 0.0);
  c.setZero();
  EXPECT_EQ(m.score(x, y, 0.5f, 0.0f, 0.1f, c), 0u);
  EXPECT_EQ(m.records().size(), 1u);
  m.update(3.1, 1.2, 0.0, 0.0, false, 0.0, 0.0);
  EXPECT_TRUE(m.records().empty());
}

TEST(Stall, RecordsExpire) {
  StallParams p;
  p.ttl = 5.0;
  StallMemory m(p);
  for (int i = 0; i <= 21; ++i) {
    m.update(0.1 * i, 0.0, 0.0, 0.0, true, 0.12, 0.0);
  }
  ASSERT_EQ(m.records().size(), 1u);
  m.update(6.0, 0.0, 0.0, 0.0, false, 0.0, 0.0);
  EXPECT_EQ(m.records().size(), 1u);
  m.update(7.2, 0.0, 0.0, 0.0, false, 0.0, 0.0);
  EXPECT_TRUE(m.records().empty());
}

TEST(Stall, ASecondStallInAnotherDirectionIsAdded) {
  StallMemory m;
  double t = 0.0;
  for (int i = 0; i <= 21; ++i, t += 0.1) {
    m.update(t, 0.0, 0.0, 0.0, true, 0.12, 0.0);
  }
  for (int i = 0; i <= 21; ++i, t += 0.1) {
    m.update(t, 0.0, 0.0, 0.0, true, 0.0, 0.12);
  }
  ASSERT_EQ(m.records().size(), 2u);
  Eigen::ArrayXXf x, y;
  fan(x, y);
  Eigen::ArrayXf c = Eigen::ArrayXf::Zero(4);
  EXPECT_EQ(m.score(x, y, 0.0f, 0.0f, 0.1f, c), 2u);
  EXPECT_FLOAT_EQ(c(2), 0.0f);
}
