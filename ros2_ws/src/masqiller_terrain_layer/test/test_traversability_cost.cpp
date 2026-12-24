#include <gtest/gtest.h>
#include <cmath>
#include "masqiller_terrain_layer/traversability_cost.hpp"

using masqiller_terrain_layer::CellTerrain;
using masqiller_terrain_layer::TraversabilityModel;
using masqiller_terrain_layer::unseenCost;
static const float NaN = std::nanf("");

TEST(Cost, StepLethal) {
  TraversabilityModel m;
  EXPECT_EQ(m.cost({0.0f, 0.06f, 0.0f, NaN}, 22.0), 254);
  EXPECT_EQ(m.cost({0.0f, 0.01f, 0.0f, NaN}, 22.0), 0);
  EXPECT_GT(m.cost({0.0f, 0.04f, 0.0f, NaN}, 22.0), 100);
}
TEST(Cost, SlopeLimitFollowsWidth) {
  TraversabilityModel m;
  EXPECT_NEAR(m.slopeLimit(-0.12, 0.0), 18.0, 1e-9);   // narrow: side slope limits
  EXPECT_NEAR(m.slopeLimit(-0.12, 0.08), 13.0, 1e-9);
  EXPECT_NEAR(m.slopeLimit(0.0, 0.0), 24.0, 1e-9);     // mid: fore/aft limits
  EXPECT_NEAR(m.slopeLimit(0.108, 0.08), 20.0, 1e-9);
  EXPECT_EQ(m.cost({17.0f, 0.0f, 0.0f, NaN}, m.slopeLimit(-0.12, 0.0)), 254);
  EXPECT_LT(m.cost({17.0f, 0.0f, 0.0f, NaN}, m.slopeLimit(0.0, 0.0)), 254);
}
TEST(Cost, Uphill) {
  TraversabilityModel m;
  EXPECT_EQ(m.cost({6.0f, 0.0f, 0.0f, -6.0f}, 24.0), m.cost({6.0f, 0.0f, 0.0f, NaN}, 24.0));
  EXPECT_GT(m.cost({6.0f, 0.0f, 0.0f, 6.0f}, 24.0), m.cost({6.0f, 0.0f, 0.0f, -6.0f}, 24.0));
  EXPECT_LT(m.cost({9.0f, 0.0f, 0.0f, 9.0f}, 24.0), 253);
}
TEST(Cost, UnseenCells) {
  EXPECT_EQ(unseenCost(255, 0, 0.0), 0);        // default off: old behaviour
  EXPECT_EQ(unseenCost(255, 0, 60.0), 60);      // unseen + master free -> moderate cost
  EXPECT_EQ(unseenCost(255, 120, 60.0), 120);   // never lowers a higher cost
  EXPECT_EQ(unseenCost(0, 0, 60.0), 0);         // seen and free stays free
  EXPECT_EQ(unseenCost(30, 30, 60.0), 30);      // seen cell keeps its terrain cost
  EXPECT_EQ(unseenCost(255, 255, 60.0), 255);   // unknown to every layer: left to allow_unknown
  EXPECT_EQ(unseenCost(255, 0, 400.0), 252);    // capped below inscribed (253): never lethal
}
TEST(Cost, Vegetation) {
  TraversabilityModel m;
  CellTerrain none{0.0f, 0.0f, 0.0f, NaN};
  CellTerrain veg{0.0f, 0.0f, 0.0f, NaN, 1.0f}, ok{0.0f, 0.0f, 0.0f, NaN, 2.0f}, block{0.0f, 0.0f, 0.0f, NaN, 3.0f};
  EXPECT_EQ(m.cost(none, 24.0), 0);                       // no 'veg' field: old behaviour
  EXPECT_EQ(m.cost(veg, 24.0), 40);
  EXPECT_EQ(m.cost(ok, 24.0), 20);
  EXPECT_EQ(m.cost(block, 24.0), 254);                    // impassable for this motor
  CellTerrain rock{0.0f, 0.09f, 0.0f, NaN, 1.0f};
  EXPECT_EQ(m.cost(rock, 24.0), 254);                     // a step inside vegetation stays lethal (hidden rock)
}
