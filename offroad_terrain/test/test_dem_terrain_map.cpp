// Unit tests for the teacher's terrain map from the DEM (dem_terrain_map.hpp).
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <vector>

#include "grid_map_core/iterators/GridMapIterator.hpp"
#include "offroad_terrain/dem_terrain_map.hpp"
#include "offroad_terrain/slope_step.hpp"

using offroad_terrain::DemGrid;
using offroad_terrain::DemTerrainMap;
using offroad_terrain::DemTerrainMapParams;
using offroad_terrain::demHeight;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kRes = 0.15;

double degrees(double rad) {return rad * 180.0 / kPi;}

// A DEM of length_x by length_y m, 1 m cells, with heights from height(x, y).
DemGrid dem(
  const std::function<double(double, double)> & height, double length_x = 40.0,
  double length_y = 20.0, double cell = 1.0)
{
  DemGrid g;
  g.length_x = length_x;
  g.length_y = length_y;
  g.cell = cell;
  const int rows = static_cast<int>(std::round(length_y / cell)) + 1;
  const int cols = static_cast<int>(std::round(length_x / cell)) + 1;
  g.heights.resize(rows, cols);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      g.heights(r, c) = height(-length_x / 2.0 + c * cell, length_y / 2.0 - r * cell);
    }
  }
  return g;
}

// A plane rising at `angle` toward `direction` (rad, from +x).
DemGrid ramp(double angle, double direction = 0.0)
{
  const double k = std::tan(angle);
  return dem([=](double x, double y) {
             return k * (x * std::cos(direction) + y * std::sin(direction));
           });
}

float at(const DemTerrainMap & map, const std::string & layer, double x, double y)
{
  return map.map().atPosition(layer, grid_map::Position(x, y));
}

const Eigen::Vector2d kOrigin(0.0, 0.0);
const std::vector<Eigen::Vector2d> kNobody;

}  // namespace

// --- demHeight --------------------------------------------------------------------------

// Two rows, three columns, 1 m apart: row 0 at y = 0.5, column 0 at x = -1.
DemGrid small()
{
  DemGrid g;
  g.length_x = 2.0;
  g.length_y = 1.0;
  g.cell = 1.0;
  g.heights.resize(2, 3);
  g.heights << 1.0, 2.0, 3.0,
    4.0, 5.0, 6.0;
  return g;
}

TEST(DemHeight, GridPointsAreTheirHeights)
{
  const DemGrid g = small();
  EXPECT_DOUBLE_EQ(demHeight(g, -1.0, 0.5), 1.0);   // row 0 is at +y, column 0 at -x
  EXPECT_DOUBLE_EQ(demHeight(g, 1.0, 0.5), 3.0);
  EXPECT_DOUBLE_EQ(demHeight(g, -1.0, -0.5), 4.0);
  EXPECT_DOUBLE_EQ(demHeight(g, 0.0, -0.5), 5.0);
  EXPECT_DOUBLE_EQ(demHeight(g, 1.0, -0.5), 6.0);
}

TEST(DemHeight, BilinearBetweenGridPoints)
{
  const DemGrid g = small();
  EXPECT_DOUBLE_EQ(demHeight(g, -0.5, 0.5), 1.5);   // along a row
  EXPECT_DOUBLE_EQ(demHeight(g, 0.0, 0.0), 3.5);    // along a column
  EXPECT_DOUBLE_EQ(demHeight(g, 0.5, 0.0), 4.0);    // the four around it, equally
  EXPECT_NEAR(demHeight(g, 0.25, 0.25), 2.0 * 0.75 * 0.75 + 3.0 * 0.25 * 0.75 +
    5.0 * 0.75 * 0.25 + 6.0 * 0.25 * 0.25, 1e-12);
}

TEST(DemHeight, ClampedToTheEdgeOutside)
{
  const DemGrid g = small();
  EXPECT_DOUBLE_EQ(demHeight(g, -5.0, 5.0), 1.0);
  EXPECT_DOUBLE_EQ(demHeight(g, 5.0, 0.0), 4.5);
  EXPECT_DOUBLE_EQ(demHeight(g, 0.0, -5.0), 5.0);
}

TEST(DemHeight, PlanesAreExact)
{
  const DemGrid g = dem([](double x, double y) {return 0.3 * x - 0.2 * y + 1.0;});
  for (double x : {-19.7, -3.21, 0.0, 0.5, 12.345}) {
    for (double y : {-9.9, -0.07, 4.5}) {
      EXPECT_NEAR(demHeight(g, x, y), 0.3 * x - 0.2 * y + 1.0, 1e-9) << x << ", " << y;
    }
  }
}

// --- DemTerrainMap ----------------------------------------------------------------------

TEST(DemTerrainMap, HasTheCostmapsLayersInItsFrame)
{
  DemTerrainMap map(ramp(0.0), DemTerrainMapParams{}, "odom");
  map.update(kOrigin, kNobody);
  EXPECT_EQ(map.map().getFrameId(), "odom");
  for (const char * layer : {"elevation", "slope", "step", "obstacle"}) {
    EXPECT_TRUE(map.map().exists(layer)) << layer;
  }
  EXPECT_NEAR(map.map().getResolution(), kRes, 1e-12);
  EXPECT_NEAR(map.map().getLength().x(), 12.0, 1e-9);
}

TEST(DemTerrainMap, ElevationIsTheDemAtCellCenters)
{
  const DemGrid g = dem([](double x, double y) {return std::sin(0.7 * x) + 0.3 * std::cos(y);});
  DemTerrainMap map(g, DemTerrainMapParams{}, "odom");
  map.update(Eigen::Vector2d(3.3, -1.2), kNobody);
  int checked = 0;
  for (grid_map::GridMapIterator it(map.map()); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.map().getPosition(*it, p);
    ASSERT_NEAR(map.map().at("elevation", *it), demHeight(g, p.x(), p.y()), 1e-5);
    ++checked;
  }
  EXPECT_EQ(checked, 80 * 80);
}

TEST(DemTerrainMap, FollowsTheRobotOnTheSameGrid)
{
  // Cells must stay on the grid of a map made at (0, 0), as the map from point clouds
  // keeps them (grid_map's move()), so that the two maps' cells cover the same ground.
  DemTerrainMap map(ramp(0.0), DemTerrainMapParams{}, "odom");
  for (const Eigen::Vector2d & robot :
    {Eigen::Vector2d(1.07, 2.33), Eigen::Vector2d(-4.51, 0.6)})
  {
    map.update(robot, kNobody);
    const grid_map::Position center = map.map().getPosition();
    EXPECT_LE(std::abs(center.x() - robot.x()), kRes / 2.0 + 1e-9);
    EXPECT_LE(std::abs(center.y() - robot.y()), kRes / 2.0 + 1e-9);
    for (grid_map::GridMapIterator it(map.map()); !it.isPastEnd(); ++it) {
      grid_map::Position p;
      map.map().getPosition(*it, p);
      const double kx = (p.x() - kRes / 2.0) / kRes;
      const double ky = (p.y() - kRes / 2.0) / kRes;
      ASSERT_NEAR(kx, std::round(kx), 1e-6);
      ASSERT_NEAR(ky, std::round(ky), 1e-6);
    }
  }
}

TEST(DemTerrainMap, FlatGroundIsLevel)
{
  DemTerrainMap map(dem([](double, double) {return 2.0;}), DemTerrainMapParams{}, "odom");
  map.update(kOrigin, kNobody);
  EXPECT_NEAR(at(map, "elevation", 1.0, 1.0), 2.0, 1e-6);
  EXPECT_NEAR(at(map, "slope", 1.0, 1.0), 0.0, 1e-6);
  EXPECT_NEAR(at(map, "step", 1.0, 1.0), 0.0, 1e-6);
}

TEST(DemTerrainMap, RampsKeepTheirAngleAndMakeNoStep)
{
  for (double angle : {10.0, 20.0, 30.0, 40.0}) {
    for (double direction : {0.0, 0.6, 1.9}) {
      DemTerrainMap map(ramp(angle * kPi / 180.0, direction), DemTerrainMapParams{}, "odom");
      map.update(kOrigin, kNobody);
      EXPECT_NEAR(degrees(at(map, "slope", 2.0, -1.0)), angle, 0.5) << angle << " " << direction;
      EXPECT_LT(at(map, "step", 2.0, -1.0), 0.01) << angle << " " << direction;
    }
  }
}

TEST(DemTerrainMap, SlopeAndStepAreTheSharedComputation)
{
  // The map from point clouds computes them with computeSlopeAndStep() and the same
  // parameters (config/terrain_map.yaml); the teacher's map must too.
  std::mt19937 random(7);
  std::uniform_real_distribution<double> rough(-0.3, 0.3);
  DemGrid g = dem([](double x, double) {return 0.4 * x;});
  for (Eigen::Index r = 0; r < g.heights.rows(); ++r) {
    for (Eigen::Index c = 0; c < g.heights.cols(); ++c) {
      g.heights(r, c) += rough(random);
    }
  }
  DemTerrainMap map(g, DemTerrainMapParams{}, "odom");
  map.update(Eigen::Vector2d(0.4, 0.2), kNobody);
  grid_map::GridMap expected = map.map();
  offroad_terrain::computeSlopeAndStep(expected, {2, 1, 2});
  for (grid_map::GridMapIterator it(map.map()); !it.isPastEnd(); ++it) {
    ASSERT_FLOAT_EQ(map.map().at("slope", *it), expected.at("slope", *it));
    ASSERT_FLOAT_EQ(map.map().at("step", *it), expected.at("step", *it));
  }
}

TEST(DemTerrainMap, NoGroundOutsideTheDem)
{
  // The DEM covers x within +-5 m; the robot stands 1 m from its edge.
  DemTerrainMap map(dem([](double, double) {return 0.0;}, 10.0, 10.0), DemTerrainMapParams{},
    "odom");
  map.update(Eigen::Vector2d(4.0, 0.0), kNobody);
  EXPECT_FALSE(std::isnan(at(map, "elevation", 4.9, 0.0)));
  EXPECT_TRUE(std::isnan(at(map, "elevation", 5.2, 0.0)));
  EXPECT_TRUE(std::isnan(at(map, "elevation", 9.0, 3.0)));
  EXPECT_FLOAT_EQ(at(map, "slope", 9.0, 3.0), 0.0f);
}

TEST(DemTerrainMap, APersonCoversTheCellsTheirCircleOverlaps)
{
  // A person at a cell's center: the cells whose nearest point is within 0.25 m are the
  // 3 x 3 around it, the 4 two cells straight out (0.225 m) and the 8 two out and one
  // aside (0.237 m); two out diagonally (0.318 m) and three out (0.375 m) are not.
  DemTerrainMap map(dem([](double x, double) {return 0.1 * x;}), DemTerrainMapParams{}, "odom");
  const double px = 0.075 + 7 * kRes;   // 1.125, a cell's center
  const double py = -0.075 - 2 * kRes;  // -0.375
  map.update(kOrigin, {Eigen::Vector2d(px, py)});
  int covered = 0;
  for (grid_map::GridMapIterator it(map.map()); !it.isPastEnd(); ++it) {
    if (!std::isnan(map.map().at("obstacle", *it))) {
      ++covered;
    }
  }
  EXPECT_EQ(covered, 21);
  EXPECT_FALSE(std::isnan(at(map, "obstacle", px + 2 * kRes, py + kRes)));
  EXPECT_TRUE(std::isnan(at(map, "obstacle", px + 2 * kRes, py + 2 * kRes)));
  EXPECT_TRUE(std::isnan(at(map, "obstacle", px + 3 * kRes, py)));
}

TEST(DemTerrainMap, APersonIsAsTallAsTheirCylinderAndTheGroundStays)
{
  DemTerrainMap map(dem([](double x, double) {return 0.1 * x;}), DemTerrainMapParams{}, "odom");
  map.update(kOrigin, {Eigen::Vector2d(2.0, 1.0)});
  const float ground = at(map, "elevation", 2.0, 1.0);
  EXPECT_NEAR(ground, demHeight(dem([](double x, double) {return 0.1 * x;}), 2.025, 0.975),
    1e-5);
  EXPECT_NEAR(at(map, "obstacle", 2.0, 1.0), ground + 1.7, 1e-5);
}

TEST(DemTerrainMap, PeopleWhoLeftAreGone)
{
  DemTerrainMap map(ramp(0.0), DemTerrainMapParams{}, "odom");
  map.update(kOrigin, {Eigen::Vector2d(2.0, 1.0)});
  map.update(kOrigin, {Eigen::Vector2d(-2.0, -1.0)});
  EXPECT_TRUE(std::isnan(at(map, "obstacle", 2.0, 1.0)));
  EXPECT_FALSE(std::isnan(at(map, "obstacle", -2.0, -1.0)));
  map.update(kOrigin, kNobody);
  EXPECT_TRUE(std::isnan(at(map, "obstacle", -2.0, -1.0)));
}

TEST(DemTerrainMap, PeopleOffTheMapAreLeftOut)
{
  DemTerrainMap map(ramp(0.0), DemTerrainMapParams{}, "odom");
  map.update(kOrigin, {Eigen::Vector2d(6.12, 0.0), Eigen::Vector2d(30.0, -40.0)});
  // The map ends at x = 6 m. A person at 6.12 m still overlaps the edge column, to
  // 5.87 m: the 4 cells within 0.22 m of y = 0. The one 50 m away covers nothing.
  EXPECT_FALSE(std::isnan(at(map, "obstacle", 5.925, 0.075)));
  int covered = 0;
  for (grid_map::GridMapIterator it(map.map()); !it.isPastEnd(); ++it) {
    covered += std::isnan(map.map().at("obstacle", *it)) ? 0 : 1;
  }
  EXPECT_EQ(covered, 4);
}
