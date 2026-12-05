// Unit tests for TerrainMapper on synthetic point clouds with known answers.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <vector>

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

TEST(TerrainMapper, LedgeShowsAsStep)
{
  TerrainMapper mapper(TerrainMapperParams{}, "odom");
  mapper.update(
    surface([](double x, double) {return x < 2.5 ? 0.0 : 0.3;}, 0.5, 5.0), kSensor, kRobot, 0.0);
  EXPECT_GT(at(mapper, "step", 2.4, 0.0), 0.29);
  EXPECT_GT(at(mapper, "step", 2.6, 0.0), 0.29);
  EXPECT_NEAR(at(mapper, "step", 1.0, 0.0), 0.0, 1e-4);
  EXPECT_NEAR(at(mapper, "step", 4.0, 0.0), 0.0, 1e-4);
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
