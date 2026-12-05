#include "offroad_terrain/obstacle_classifier.hpp"

namespace offroad_terrain
{

ObstacleMask classifyObstacleCells(
  const CellHeights & min_z, const CellHeights & max_z, const ObstacleParams & params)
{
  // TODO(CWK): implement so that test/test_obstacle_classifier.cpp passes.
  // Until then every cell is terrain, which is the old behavior (known issue #4).
  (void)max_z;
  (void)params;
  return ObstacleMask::Constant(min_z.rows(), min_z.cols(), false);
}

}  // namespace offroad_terrain
