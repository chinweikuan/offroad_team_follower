// The rules of terrainCost (include/offroad_costmap/terrain_cost.hpp).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include "offroad_costmap/terrain_cost.hpp"

using offroad_costmap::CostParams;
using offroad_costmap::kFree;
using offroad_costmap::kLethal;
using offroad_costmap::kMaxPassable;
using offroad_costmap::TerrainCell;
using offroad_costmap::terrainCost;
using offroad_costmap::validate;

namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kDeg = 3.14159265358979323846 / 180.0;

TerrainCell ground(double slope_deg, double step = 0.0)
{
  return TerrainCell{true, static_cast<float>(slope_deg * kDeg), static_cast<float>(step), kNaN};
}

const CostParams kParams{};  // 10 and 35 degrees, 0.15 m

}  // namespace

TEST(TerrainCost, DefaultsMatchTheAdr)
{
  EXPECT_NEAR(kParams.slope_start, 10.0 * kDeg, 1e-4);
  EXPECT_NEAR(kParams.slope_lethal, 35.0 * kDeg, 1e-4);
  EXPECT_DOUBLE_EQ(kParams.lethal_step, 0.15);
}

TEST(TerrainCost, FlatAndGentleGroundIsFree)
{
  EXPECT_EQ(terrainCost(ground(0.0), kParams), kFree);
  EXPECT_EQ(terrainCost(ground(10.0), kParams), kFree);
}

TEST(TerrainCost, CostRisesWithTheSlopeAndStaysPassable)
{
  unsigned char previous = kFree;
  for (double deg = 11.0; deg < 35.0; deg += 1.0) {
    const auto cost = terrainCost(ground(deg), kParams);
    ASSERT_TRUE(cost.has_value());
    EXPECT_GT(*cost, previous) << deg << " degrees";
    EXPECT_LE(*cost, kMaxPassable) << deg << " degrees";
    previous = *cost;
  }
  // Just above the start is already not free, and just below lethal is at most 252.
  EXPECT_GE(*terrainCost(ground(10.01), kParams), 1);
  EXPECT_EQ(*terrainCost(ground(34.999), kParams), kMaxPassable);
}

TEST(TerrainCost, SteepSlopesAreLethal)
{
  // The map stores slopes as float: 35 degrees rounds to just below the threshold.
  EXPECT_EQ(terrainCost(ground(35.01), kParams), kLethal);
  EXPECT_EQ(terrainCost(ground(40.0), kParams), kLethal);
}

TEST(TerrainCost, HighStepsAreLethal)
{
  EXPECT_EQ(terrainCost(ground(0.0, 0.14), kParams), kFree);
  EXPECT_EQ(terrainCost(ground(0.0, 0.15), kParams), kLethal);
  EXPECT_EQ(terrainCost(ground(15.0, 0.30), kParams), kLethal);
}

TEST(TerrainCost, ObstaclesAreLethalEvenWithTheGroundHidden)
{
  TerrainCell person{false, kNaN, 0.0f, 1.7f};
  EXPECT_EQ(terrainCost(person, kParams), kLethal);
  person.observed = true;
  person.slope = 0.0f;
  EXPECT_EQ(terrainCost(person, kParams), kLethal);
}

// Unseen cells are left to Nav2, except hidden drops, which the terrain map infers and
// feeds into the step layer.
TEST(TerrainCost, UnseenCellsAreLeftAloneExceptDrops)
{
  EXPECT_EQ(terrainCost(TerrainCell{false, kNaN, 0.0f, kNaN}, kParams), std::nullopt);
  EXPECT_EQ(terrainCost(TerrainCell{false, kNaN, 0.5f, kNaN}, kParams), kLethal);
}

TEST(TerrainCost, NanSlopeOrStepCountsAsZero)
{
  EXPECT_EQ(terrainCost(TerrainCell{true, kNaN, 0.0f, kNaN}, kParams), kFree);
  EXPECT_EQ(terrainCost(TerrainCell{true, 0.0f, kNaN, kNaN}, kParams), kFree);
}

TEST(TerrainCost, RejectsInvalidParameters)
{
  EXPECT_NO_THROW(validate(kParams));
  CostParams p;
  p.slope_start = p.slope_lethal;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = CostParams{};
  p.slope_start = -0.1;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = CostParams{};
  p.lethal_step = 0.0;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = CostParams{};
  p.slope_lethal = std::nan("");
  EXPECT_THROW(validate(p), std::invalid_argument);
}
