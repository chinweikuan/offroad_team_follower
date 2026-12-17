// computeSlopeAndStep reads the elevation matrix by index (ADR 0024); the reference
// implementation (slope_step_reference.hpp) looked every neighbor up by layer name and
// position. On the same maps the two must give exactly the same slope and step.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "grid_map_core/GridMap.hpp"
#include "offroad_terrain/slope_step.hpp"
#include "slope_step_reference.hpp"

namespace
{

using offroad_terrain::SlopeStepParams;

// A 12 x 12 m map of 0.15 m cells: a 28 degree slope with noise, ledges and unobserved
// cells; moved, so its start index is not the default unless `moved` is false.
grid_map::GridMap randomMap(unsigned seed, bool moved)
{
  grid_map::GridMap map({"elevation", "slope", "step"});
  map.setGeometry(grid_map::Length(12.0, 12.0), 0.15, grid_map::Position(0.0, 0.0));
  if (moved) {
    map.move(grid_map::Position(1.37, -2.11));
  }
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> noise(-0.04f, 0.04f);
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  const float rise = std::tan(28.0f * static_cast<float>(M_PI) / 180.0f);
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    map.getPosition(*it, p);
    float z = rise * static_cast<float>(p.x()) + noise(rng);
    if (unit(rng) < 0.03f) {
      z += 0.3f;   // a ledge
    }
    if (unit(rng) < 0.2f) {
      z = std::numeric_limits<float>::quiet_NaN();   // unobserved
    }
    map.at("elevation", *it) = z;
  }
  return map;
}

void expectSame(const grid_map::GridMap & a, const grid_map::GridMap & b)
{
  int compared = 0;
  for (grid_map::GridMapIterator it(a); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    a.getPosition(*it, p);
    for (const char * layer : {"slope", "step"}) {
      const float x = a.at(layer, *it);
      const float y = b.atPosition(layer, p);
      ASSERT_EQ(x, y) << layer << " at (" << p.x() << ", " << p.y() << ")";
    }
    ++compared;
  }
  EXPECT_EQ(compared, 80 * 80);
}

class SlopeStep : public ::testing::TestWithParam<std::tuple<int, int, bool>> {};

TEST_P(SlopeStep, SameAsReference)
{
  const auto [window, step_cells, moved] = GetParam();
  SlopeStepParams params;
  params.neighbor_cells = 2;
  params.step_cells = step_cells;
  params.slope_window_cells = window;
  for (unsigned seed = 0; seed < 5; ++seed) {
    grid_map::GridMap fast = randomMap(seed, moved);
    grid_map::GridMap reference = randomMap(seed, moved);
    offroad_terrain::computeSlopeAndStep(fast, params);
    offroad_terrain::reference::computeSlopeAndStep(reference, params);
    expectSame(reference, fast);
  }
}

INSTANTIATE_TEST_SUITE_P(
  Params, SlopeStep,
  ::testing::Combine(::testing::Values(0, 2), ::testing::Values(1, 2), ::testing::Bool()));

}  // namespace
