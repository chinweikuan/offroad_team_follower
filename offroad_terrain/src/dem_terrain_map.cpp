#include "offroad_terrain/dem_terrain_map.hpp"

#include <limits>
#include <utility>

namespace offroad_terrain
{

double demHeight(const DemGrid & dem, double x, double y)
{
  // TODO(phase 2.e): bilinear interpolation, see dem_terrain_map.hpp.
  (void)dem;
  (void)x;
  (void)y;
  return std::numeric_limits<double>::quiet_NaN();
}

DemTerrainMap::DemTerrainMap(
  DemGrid dem, const DemTerrainMapParams & params, const std::string & frame_id)
: dem_(std::move(dem)),
  params_(params),
  map_({"elevation", "slope", "step", "obstacle"})
{
  // As TerrainMapper makes its map, so that both maps' cells lie on the same grid.
  map_.setFrameId(frame_id);
  map_.setGeometry(
    grid_map::Length(params_.length_x, params_.length_y), params_.resolution,
    grid_map::Position(0.0, 0.0));
  map_.setBasicLayers({"elevation"});
}

void DemTerrainMap::update(
  const Eigen::Vector2d & robot, const std::vector<Eigen::Vector2d> & people)
{
  // TODO(phase 2.e): see dem_terrain_map.hpp.
  (void)robot;
  (void)people;
}

}  // namespace offroad_terrain
