// The requirements for classifyObstacleCells (src/obstacle_classifier.cpp).
//
// Grids are small. Heights are in meters; think of cells as 0.15 m wide, as in the
// terrain map, although the function does not need the cell size.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "offroad_terrain/obstacle_classifier.hpp"

using offroad_terrain::CellHeights;
using offroad_terrain::classifyObstacleCells;
using offroad_terrain::ObstacleMask;
using offroad_terrain::ObstacleParams;

namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

CellHeights constant(int rows, int cols, float value)
{
  return CellHeights::Constant(rows, cols, value);
}

int countObstacles(const ObstacleMask & mask)
{
  return static_cast<int>(mask.count());
}

}  // namespace

TEST(ObstacleClassifier, NothingSeenMeansNoObstacles)
{
  const CellHeights unseen = constant(10, 10, kNaN);
  const ObstacleMask mask = classifyObstacleCells(unseen, unseen, ObstacleParams{});
  EXPECT_EQ(mask.rows(), 10);
  EXPECT_EQ(mask.cols(), 10);
  EXPECT_EQ(countObstacles(mask), 0);
}

TEST(ObstacleClassifier, FlatGroundHasNoObstacles)
{
  const CellHeights ground = constant(10, 10, 0.0f);
  EXPECT_EQ(countObstacles(classifyObstacleCells(ground, ground, ObstacleParams{})), 0);
}

// Slopes are terrain, not obstacles. Over 3 cells of 0.15 m, a 45 degree slope rises
// 0.45 m, just under the 0.5 m threshold.
TEST(ObstacleClassifier, SlopesUpTo45DegreesAreNotObstacles)
{
  CellHeights ramp(10, 10);
  for (int r = 0; r < 10; ++r) {
    for (int c = 0; c < 10; ++c) {
      ramp(r, c) = 0.15f * static_cast<float>(c);  // 45 degrees along the columns
    }
  }
  EXPECT_EQ(countObstacles(classifyObstacleCells(ramp, ramp, ObstacleParams{})), 0);
}

// A person standing on flat ground: their cell has points from the feet (0 m) to the
// head (1.7 m).
TEST(ObstacleClassifier, PersonOnFlatGroundIsAnObstacle)
{
  CellHeights min_z = constant(10, 10, 0.0f);
  CellHeights max_z = constant(10, 10, 0.0f);
  max_z(5, 5) = 1.7f;
  const ObstacleMask mask = classifyObstacleCells(min_z, max_z, ObstacleParams{});
  EXPECT_TRUE(mask(5, 5));
  EXPECT_EQ(countObstacles(mask), 1);
}

// Cells that see only a person's upper body, with the ground behind them hidden, are
// obstacles too: their local ground comes from the neighboring cells.
TEST(ObstacleClassifier, UpperBodyWithoutGroundIsAnObstacle)
{
  CellHeights min_z = constant(10, 10, 0.0f);
  CellHeights max_z = constant(10, 10, 0.0f);
  for (int r = 4; r <= 6; ++r) {
    min_z(r, 6) = 0.8f;
    max_z(r, 6) = 1.7f;
    min_z(r, 7) = kNaN;  // hidden behind the person
    max_z(r, 7) = kNaN;
  }
  const ObstacleMask mask = classifyObstacleCells(min_z, max_z, ObstacleParams{});
  for (int r = 4; r <= 6; ++r) {
    EXPECT_TRUE(mask(r, 6)) << "row " << r;
    EXPECT_FALSE(mask(r, 7)) << "row " << r;
  }
  EXPECT_EQ(countObstacles(mask), 3);
}

// Low things, such as a bush or a small rock, stay terrain; the terrain map's step and
// slope layers deal with them.
TEST(ObstacleClassifier, LowThingsAreTerrain)
{
  CellHeights min_z = constant(10, 10, 0.0f);
  CellHeights max_z = constant(10, 10, 0.0f);
  max_z(5, 5) = 0.3f;
  EXPECT_EQ(countObstacles(classifyObstacleCells(min_z, max_z, ObstacleParams{})), 0);
}

TEST(ObstacleClassifier, ThresholdIsStrictlyMoreThanObstacleHeight)
{
  CellHeights min_z = constant(10, 10, 0.0f);
  CellHeights max_z = constant(10, 10, 0.0f);
  max_z(2, 2) = 0.49f;
  max_z(7, 7) = 0.51f;
  ObstacleParams params;
  params.obstacle_height = 0.5f;
  const ObstacleMask mask = classifyObstacleCells(min_z, max_z, params);
  EXPECT_FALSE(mask(2, 2));
  EXPECT_TRUE(mask(7, 7));
}

// The local ground comes only from cells within ground_radius_cells. On a 1 m ledge,
// the top cells next to the edge see the low ground and become obstacles (the ledge is
// impassable either way); top cells farther from the edge do not.
TEST(ObstacleClassifier, LocalGroundComesFromTheWindowOnly)
{
  CellHeights ground = constant(5, 12, 0.0f);
  ground.rightCols(6).setConstant(1.0f);  // columns 6..11 are 1 m higher
  ObstacleParams params;
  params.ground_radius_cells = 3;
  const ObstacleMask mask = classifyObstacleCells(ground, ground, params);
  for (int r = 0; r < 5; ++r) {
    for (int c = 0; c < 12; ++c) {
      const bool near_edge_on_top = c >= 6 && c <= 8;   // within 3 columns of column 5
      EXPECT_EQ(mask(r, c), near_edge_on_top) << "row " << r << ", column " << c;
    }
  }
}

TEST(ObstacleClassifier, RadiusZeroUsesOnlyTheCellItself)
{
  CellHeights min_z = constant(3, 3, 0.0f);
  CellHeights max_z = constant(3, 3, 0.0f);
  min_z(1, 1) = 1.0f;  // a cell holding only a high point, e.g. an overhanging branch
  max_z(1, 1) = 1.2f;
  ObstacleParams params;
  params.ground_radius_cells = 0;
  EXPECT_EQ(countObstacles(classifyObstacleCells(min_z, max_z, params)), 0);
  params.ground_radius_cells = 1;
  EXPECT_TRUE(classifyObstacleCells(min_z, max_z, params)(1, 1));
}

// Unobserved neighbors must not count as ground at height 0.
TEST(ObstacleClassifier, UnobservedNeighborsAreIgnored)
{
  CellHeights min_z = constant(7, 7, kNaN);
  CellHeights max_z = constant(7, 7, kNaN);
  min_z(3, 3) = 5.0f;  // one observed cell, on flat ground high up
  max_z(3, 3) = 5.0f;
  EXPECT_EQ(countObstacles(classifyObstacleCells(min_z, max_z, ObstacleParams{})), 0);
}

TEST(ObstacleClassifier, WindowStopsAtTheGridEdges)
{
  CellHeights min_z = constant(4, 4, 0.0f);
  CellHeights max_z = constant(4, 4, 0.0f);
  max_z(0, 0) = 1.7f;   // a person in a corner
  max_z(3, 3) = 1.7f;   // and in the opposite corner
  const ObstacleMask mask = classifyObstacleCells(min_z, max_z, ObstacleParams{});
  EXPECT_TRUE(mask(0, 0));
  EXPECT_TRUE(mask(3, 3));
  EXPECT_EQ(countObstacles(mask), 2);
}

TEST(ObstacleClassifier, RejectsInvalidInput)
{
  const CellHeights a = constant(3, 3, 0.0f);
  const CellHeights b = constant(3, 4, 0.0f);
  EXPECT_THROW(classifyObstacleCells(a, b, ObstacleParams{}), std::invalid_argument);
  ObstacleParams params;
  params.ground_radius_cells = -1;
  EXPECT_THROW(classifyObstacleCells(a, a, params), std::invalid_argument);
  params = ObstacleParams{};
  params.obstacle_height = -0.1f;
  EXPECT_THROW(classifyObstacleCells(a, a, params), std::invalid_argument);
}
