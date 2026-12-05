#include "offroad_costmap/terrain_cost.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace offroad_costmap
{

void validate(const CostParams & params)
{
  // Written so that NaN fails every check.
  if (!(params.slope_start >= 0.0) || !(params.slope_lethal > params.slope_start)) {
    throw std::invalid_argument("need 0 <= slope_start < slope_lethal");
  }
  if (!(params.lethal_step > 0.0)) {
    throw std::invalid_argument("lethal_step must be positive");
  }
}

std::optional<unsigned char> terrainCost(const TerrainCell & cell, const CostParams & params)
{
  if (!std::isnan(cell.obstacle)) {
    return kLethal;
  }
  const double step = std::isnan(cell.step) ? 0.0 : cell.step;
  if (step >= params.lethal_step) {
    return kLethal;
  }
  if (!cell.observed) {
    return std::nullopt;
  }
  const double slope = std::isnan(cell.slope) ? 0.0 : cell.slope;
  if (slope >= params.slope_lethal) {
    return kLethal;
  }
  if (slope > params.slope_start) {
    const double t = (slope - params.slope_start) / (params.slope_lethal - params.slope_start);
    // t is in (0, 1); ceil keeps the smallest rise above 0 and the largest at 252.
    const double cost = std::ceil(t * kMaxPassable);
    return static_cast<unsigned char>(std::clamp(cost, 1.0, double{kMaxPassable}));
  }
  return kFree;
}

}  // namespace offroad_costmap
