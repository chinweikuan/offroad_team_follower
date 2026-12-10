// Unit tests for TerrainMapper on synthetic point clouds with known answers.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <functional>
#include <vector>

#include "grid_map_core/iterators/GridMapIterator.hpp"
#include "offroad_terrain/terrain_mapper.hpp"

using offroad_terrain::TerrainMapper;
using offroad_terrain::TerrainMapperParams;

namespace
{

constexpr double kPi = 3.14159265358979323846;

// Points every 1 cm on the surface z = height(x, y), for x in [x0, x1], |y| <= half_width.
// Each cell keeps its highest point, so sparse points make slopes noisy: with 5 cm
// spacing, a 20 degree ramp read up to 3 degrees off. Dense points test the computation.
std::vector<Eigen::Vector3f> surface(
  const std::function<double(double, double)> & height, double x0, double x1,
  double half_width = 2.0)
{
  constexpr double spacing = 0.01;
  std::vector<Eigen::Vector3f> points;
  const int nx = static_cast<int>(std::round((x1 - x0) / spacing));
  const int ny = static_cast<int>(std::round(2.0 * half_width / spacing));
  for (int i = 0; i <= nx; ++i) {
    for (int j = 0; j <= ny; ++j) {
      const double x = x0 + i * spacing;
      const double y = -half_width + j * spacing;
      points.emplace_back(x, y, height(x, y));
    }
  }
  return points;
}

float at(const TerrainMapper & mapper, const std::string & layer, double x, double y)
{
  return mapper.map().atPosition(layer, grid_map::Position(x, y));
}

const Eigen::Vector3d kSensor(0.18, 0.0, 0.5);
const Eigen::Vector3d kRobot(0.0, 0.0, 0.0);

}  // namespace

TEST(TerrainMapper, FlatGroundIsLevel)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  mapper.update(surface([](double, double) {return 0.0;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  EXPECT_NEAR(at(mapper, "elevation", 2.0, 0.0), 0.0, 1e-4);
  EXPECT_NEAR(at(mapper, "slope", 2.0, 0.0), 0.0, 1e-4);
  EXPECT_NEAR(at(mapper, "step", 2.0, 0.0), 0.0, 1e-4);
}

TEST(TerrainMapper, RampSlopeMatchesItsAngle)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  const double k = std::tan(20.0 * kPi / 180.0);
  // The cell keeps its highest point, so the cell's elevation is biased up by at most
  // one cell of rise; the slope is not affected.
  mapper.update(surface([k](double x, double) {return k * x;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  EXPECT_NEAR(at(mapper, "slope", 2.5, 0.0), 20.0 * kPi / 180.0, 1.0 * kPi / 180.0);
  EXPECT_NEAR(at(mapper, "slope", 3.5, 1.0), 20.0 * kPi / 180.0, 1.0 * kPi / 180.0);
}

TEST(TerrainMapper, MeanCellHeightIsTheCellsCenterOnARamp)
{
  // With every point of a cell seen, the mean is the height at the cell's center, while
  // the highest point is half a cell of rise above it.
  TerrainMapperParams params;
  params.cell_height_mean = true;
  TerrainMapper mean_mapper(params, "odom");
  TerrainMapper max_mapper(TerrainMapperParams{}, "odom");
  const double k = std::tan(25.0 * kPi / 180.0);
  const auto ramp = surface([k](double x, double) {return k * x;}, 0.5, 5.0);
  mean_mapper.update(ramp, kSensor, kRobot, 0.0);
  max_mapper.update(ramp, kSensor, kRobot, 0.0);
  grid_map::Position center;
  grid_map::Index index;
  ASSERT_TRUE(mean_mapper.map().getIndex(grid_map::Position(2.5, 0.0), index));
  mean_mapper.map().getPosition(index, center);
  EXPECT_NEAR(at(mean_mapper, "elevation", 2.5, 0.0), k * center.x(), 0.005);
  EXPECT_NEAR(at(max_mapper, "elevation", 2.5, 0.0) - at(mean_mapper, "elevation", 2.5, 0.0),
    k * 0.15 / 2.0, 0.01);
  EXPECT_NEAR(at(mean_mapper, "slope", 2.5, 0.0), 25.0 * kPi / 180.0, 1.0 * kPi / 180.0);
}

TEST(TerrainMapper, LedgeShowsAsStep)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  mapper.update(
    surface([](double x, double) {return x < 2.5 ? 0.0 : 0.3;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  // Steps compare adjacent cells, so the cells on both sides of the edge are marked;
  // which positions those are depends on where the cell boundaries fall.
  const auto largest_step = [&mapper](double x0, double x1) {
      float largest = 0.0f;
      for (double x = x0; x <= x1; x += 0.05) {
        largest = std::max(largest, at(mapper, "step", x, 0.0));
      }
      return largest;
    };
  EXPECT_GT(largest_step(2.30, 2.45), 0.29);  // the low side, up to 0.2 m before the edge
  EXPECT_GT(largest_step(2.50, 2.70), 0.29);  // the high side
  EXPECT_NEAR(at(mapper, "step", 1.0, 0.0), 0.0, 1e-4);
  EXPECT_NEAR(at(mapper, "step", 4.0, 0.0), 0.0, 1e-4);
}

// A plain 20 degree slope is not a step. Comparing cells 2 apart (0.3 m) once made it
// one: 0.3 m * tan(20 deg) = 0.11 m, over the 0.1 m lethal step.
TEST(TerrainMapper, SlopeIsNotAStep)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  const double k = std::tan(20.0 * kPi / 180.0);
  mapper.update(surface([k](double x, double) {return k * x;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  for (double x = 1.0; x <= 4.5; x += 0.5) {
    EXPECT_LT(at(mapper, "step", x, 0.0), 0.07) << "x = " << x;
  }
}

TEST(TerrainMapper, IgnoresTheRobotsOwnBody)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  mapper.update(
    surface([](double, double) {return 0.3;}, -0.4, 0.4, 0.4), kSensor, kRobot, 0.0);
  EXPECT_TRUE(std::isnan(at(mapper, "elevation", 0.2, 0.0)));
}

// Known issue #6 of ros2_offroad_follower: an absolute height band dropped terrain far
// from the start height. The band is now relative to the robot.
TEST(TerrainMapper, WorksAtAnyElevation)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  const Eigen::Vector3d robot(0.0, 0.0, 50.0);
  mapper.update(
    surface([](double, double) {return 50.0;}, 0.5, 5.0), kSensor + robot, robot, 0.0);
  EXPECT_NEAR(at(mapper, "elevation", 2.0, 0.0), 50.0, 1e-3);
  // Points far above or below the robot are outside the band.
  TerrainMapper other(TerrainMapperParams{}, "odom");
  other.update(surface([](double, double) {return 10.0;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  EXPECT_TRUE(std::isnan(at(other, "elevation", 2.0, 0.0)));
}

TEST(TerrainMapper, ForgetsCellsNotSeenForTooLong)
{
  TerrainMapperParams params;
  params.max_cell_age = 10.0;
  TerrainMapper mapper(params, "odom");
  mapper.update(surface([](double, double) {return 0.0;}, 0.5, 5.0), kSensor, kRobot, 100.0);
  mapper.update({}, kSensor, kRobot, 105.0);
  EXPECT_FALSE(std::isnan(at(mapper, "elevation", 2.0, 0.0)));
  mapper.update({}, kSensor, kRobot, 111.0);
  EXPECT_TRUE(std::isnan(at(mapper, "elevation", 2.0, 0.0)));
}

TEST(TerrainMapper, MapFollowsTheRobot)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  mapper.update(surface([](double, double) {return 0.0;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  const Eigen::Vector3d moved(20.0, 0.0, 0.0);
  mapper.update({}, kSensor + moved, moved, 1.0);
  const grid_map::Position center = mapper.map().getPosition();
  EXPECT_NEAR(center.x(), 20.0, mapper.map().getResolution());
  EXPECT_FALSE(mapper.map().isInside(grid_map::Position(2.0, 0.0)));
}

// Ground beyond a ledge is hidden behind its edge. Rays that land far below it pass
// over the hidden cells low enough to show that the ground there must fall away.
TEST(TerrainMapper, DetectsDropBehindALedge)
{
  TerrainMapperParams params;
  params.drop_ray_stride = 1;
  TerrainMapper mapper(params, "odom");
  std::vector<Eigen::Vector3f> points = surface([](double, double) {return 0.0;}, 0.5, 3.0);
  for (double y = -1.0; y <= 1.0; y += 0.05) {
    points.emplace_back(5.5, y, -2.0);  // the bottom, 2 m below the ledge
  }
  mapper.update(points, kSensor, kRobot, 0.0);
  EXPECT_GT(at(mapper, "drop", 3.3, 0.0), 0.3);
  EXPECT_GT(at(mapper, "step", 3.3, 0.0), 0.3);
  EXPECT_NEAR(at(mapper, "drop", 2.0, 0.0), 0.0, 1e-4);
}

// A gentle downhill seen at a grazing angle is not a drop.
TEST(TerrainMapper, GentleDownhillIsNotADrop)
{
  TerrainMapperParams params;
  params.drop_ray_stride = 1;
  TerrainMapper mapper(params, "odom");
  const double k = std::tan(10.0 * kPi / 180.0);
  mapper.update(
    surface([k](double x, double) {return -k * x;}, 0.5, 5.5), kSensor, kRobot, 0.0);
  for (double x = 1.0; x <= 5.0; x += 0.5) {
    EXPECT_NEAR(at(mapper, "drop", x, 0.0), 0.0, 1e-4) << "x = " << x;
  }
}

// Known issue #4: a person standing on flat ground, 2.5 m ahead. Points on a 0.25 m
// radius column from the feet to 1.7 m.
namespace
{
std::vector<Eigen::Vector3f> personAt(double px, double py)
{
  std::vector<Eigen::Vector3f> points;
  for (int k = 0; k < 24; ++k) {
    const double angle = 2.0 * kPi * k / 24.0;
    for (double z = 0.0; z <= 1.7; z += 0.05) {
      points.emplace_back(px + 0.25 * std::cos(angle), py + 0.25 * std::sin(angle), z);
    }
  }
  return points;
}
}  // namespace

TEST(TerrainMapperObstacles, PersonIsAnObstacleNotTerrain)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  std::vector<Eigen::Vector3f> points = surface([](double, double) {return 0.0;}, 0.5, 5.0);
  const std::vector<Eigen::Vector3f> person = personAt(2.5, 0.0);
  points.insert(points.end(), person.begin(), person.end());
  mapper.update(points, kSensor, kRobot, 0.0);
  // The person is in the obstacle layer ...
  EXPECT_GT(at(mapper, "obstacle", 2.25, 0.0), 1.5);
  EXPECT_GT(at(mapper, "obstacle", 2.75, 0.0), 1.5);
  // ... and leaves no block in the terrain: no high elevation and no steps around it.
  const grid_map::GridMap & map = mapper.map();
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    const float z = map.at("elevation", *it);
    EXPECT_TRUE(std::isnan(z) || z < 0.05f) << "elevation " << z << " at " << p.transpose();
    EXPECT_LT(map.at("step", *it), 0.05f) << "step at " << p.transpose();
  }
}

TEST(TerrainMapperObstacles, ObstacleClearsWhenTheGroundIsSeenAgain)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  const std::vector<Eigen::Vector3f> ground = surface([](double, double) {return 0.0;}, 0.5, 5.0);
  std::vector<Eigen::Vector3f> points = ground;
  const std::vector<Eigen::Vector3f> person = personAt(2.5, 0.0);
  points.insert(points.end(), person.begin(), person.end());
  mapper.update(points, kSensor, kRobot, 0.0);
  ASSERT_FALSE(std::isnan(at(mapper, "obstacle", 2.25, 0.0)));
  mapper.update(ground, kSensor, kRobot, 0.5);   // the person walked away
  EXPECT_TRUE(std::isnan(at(mapper, "obstacle", 2.25, 0.0)));
  EXPECT_NEAR(at(mapper, "elevation", 2.25, 0.0), 0.0, 1e-4);
}

TEST(TerrainMapperObstacles, ObstacleIsForgottenWhenOutOfView)
{
  TerrainMapperParams params;
  params.obstacle_max_age = 3.0;
  TerrainMapper mapper(params, "odom");
  std::vector<Eigen::Vector3f> points = surface([](double, double) {return 0.0;}, 0.5, 5.0);
  const std::vector<Eigen::Vector3f> person = personAt(2.5, 0.0);
  points.insert(points.end(), person.begin(), person.end());
  mapper.update(points, kSensor, kRobot, 0.0);
  mapper.update({}, kSensor, kRobot, 2.0);
  EXPECT_FALSE(std::isnan(at(mapper, "obstacle", 2.25, 0.0)));
  mapper.update({}, kSensor, kRobot, 3.5);
  EXPECT_TRUE(std::isnan(at(mapper, "obstacle", 2.25, 0.0)));
}

// Slope and step against the local slope (ADR 0019). A cell's height is off by a few
// centimeters where a scan covers only part of it, the same way scan after scan: on Weasel
// Trail's 28 degree stretch the map's heights were within 0.04 m of the elevation model,
// yet adjacent cells, which differ by 0.11 m there, showed steps of 0.16 m and slopes of up
// to 42 degrees. Here every cell gets a fixed offset of up to 4 cm.
namespace
{
double cellOffset(double x, double y)
{
  const auto ix = static_cast<int64_t>(std::floor(x / 0.15));
  const auto iy = static_cast<int64_t>(std::floor(y / 0.15));
  const int64_t hash = ((ix * 73856093) ^ (iy * 19349663)) & 0xffff;
  return (static_cast<double>(hash) / 0xffff - 0.5) * 0.08;
}

TerrainMapperParams localSlope()
{
  TerrainMapperParams params;
  params.cell_height_mean = true;
  params.slope_window_cells = 2;
  return params;
}

float maxOver(const TerrainMapper & mapper, const std::string & layer, double x0, double x1)
{
  float out = 0.0f;
  for (double x = x0; x <= x1; x += 0.15) {
    for (double y = -1.0; y <= 1.0; y += 0.15) {
      out = std::max(out, at(mapper, layer, x, y));
    }
  }
  return out;
}
}  // namespace

TEST(TerrainMapperLocalSlope, OffsetCellsOnASteepSlopeMakeNoFalseStep)
{
  const double k = std::tan(28.0 * kPi / 180.0);
  const auto points = surface([k](double x, double y) {return k * x + cellOffset(x, y);},
      0.5, 5.0);
  TerrainMapperParams raw;
  raw.cell_height_mean = true;
  TerrainMapper before(raw, "odom");
  before.update(points, kSensor, kRobot, 0.0);
  // Raw differences: false steps or slopes (the bug this guards against).
  ASSERT_TRUE(maxOver(before, "step", 1.5, 4.0) >= 0.15f ||
    maxOver(before, "slope", 1.5, 4.0) >= 35.0 * kPi / 180.0);
  TerrainMapper mapper(localSlope(), "odom");
  mapper.update(points, kSensor, kRobot, 0.0);
  EXPECT_LT(maxOver(mapper, "step", 1.5, 4.0), 0.1f);
  EXPECT_LT(maxOver(mapper, "slope", 1.5, 4.0), 31.0 * kPi / 180.0);
  EXPECT_NEAR(at(mapper, "slope", 3.0, 0.0), 28.0 * kPi / 180.0, 1.5 * kPi / 180.0);
}

TEST(TerrainMapperLocalSlope, LedgeOnASteepSlopeIsStillAStep)
{
  const double k = std::tan(28.0 * kPi / 180.0);
  TerrainMapper mapper(localSlope(), "odom");
  mapper.update(surface([k](double x, double) {return k * x + (x >= 3.0 ? 0.18 : 0.0);},
      0.5, 5.0), kSensor, kRobot, 0.0);
  EXPECT_GT(at(mapper, "step", 3.075, 0.0), 0.15f);
  EXPECT_LT(at(mapper, "step", 2.0, 0.0), 0.05f);
}

TEST(TerrainMapperLocalSlope, SlopesKeepTheirAngle)
{
  for (const double degrees : {30.0, 40.0}) {
    const double k = std::tan(degrees * kPi / 180.0);
    TerrainMapper mapper(localSlope(), "odom");
    mapper.update(surface([k](double x, double) {return k * x;}, 0.5, 5.0), kSensor, kRobot,
      0.0);
    // At x = 2 m, below the height band's top (max_relative_z) even at 40 degrees.
    EXPECT_NEAR(at(mapper, "slope", 2.0, 0.0), degrees * kPi / 180.0, 0.5 * kPi / 180.0);
    EXPECT_LT(at(mapper, "step", 2.0, 0.0), 0.01f);
  }
}
