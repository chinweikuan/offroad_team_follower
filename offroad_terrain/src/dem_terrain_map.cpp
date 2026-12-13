#include "offroad_terrain/dem_terrain_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "grid_map_core/iterators/GridMapIterator.hpp"
#include "offroad_terrain/slope_step.hpp"

namespace offroad_terrain
{

double demHeight(const DemGrid & dem, double x, double y)
{
  // Fractional grid coordinates: columns run from -x, rows from +y.
  double c = (x + dem.length_x / 2) / dem.cell;
  double r = (dem.length_y / 2 - y) / dem.cell;

  // Outside the grid, clamp to the edge.
  c = std::clamp(c, 0.0, static_cast<double>(dem.heights.cols() - 1));
  r = std::clamp(r, 0.0, static_cast<double>(dem.heights.rows() - 1));

  // Bilinear interpolation between the four grid points around (r, c).
  // The four points are at
  //   (r0, c0)  (r0, c1)
  //   (r1, c0)  (r1, c1)
  const Eigen::Index r0 = static_cast<Eigen::Index>(std::floor(r));
  const Eigen::Index r1 = static_cast<Eigen::Index>(std::ceil(r));
  const Eigen::Index c0 = static_cast<Eigen::Index>(std::floor(c));
  const Eigen::Index c1 = static_cast<Eigen::Index>(std::ceil(c));

  // Bilinear: each grid point weighs the area of the rectangle opposite it.
  const double fc = c - c0;
  const double fr = r - r0;
  const double height = (1 - fc) * (1 - fr) * dem.heights(r0, c0) +
        fc * (1 - fr) * dem.heights(r0, c1) +
        (1 - fc) * fr * dem.heights(r1, c0) +
        fc * fr * dem.heights(r1, c1);
  return height;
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
  // Center the map on the robot, so that cells stay on the same grid
  // as when the map was made at (0, 0).
  map_.move(robot);

  // Fill the map with the DEM heights at each cell's center,
  // or NaN if the center is outside the DEM.
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    grid_map::Position position;
    map_.getPosition(*it, position);

    if (std::abs(position.x()) > dem_.length_x / 2
       || std::abs(position.y()) > dem_.length_y / 2) {
      map_.at("elevation", *it) = std::numeric_limits<double>::quiet_NaN();
    } else {
      map_.at("elevation", *it) = demHeight(dem_, position.x(), position.y());
    }
  }

  // Compute slope and step using the shared computation function.
  computeSlopeAndStep(map_, params_.slope_step);

  // Mark cells as obstacles if they overlap with any person's circle.
  const double res = map_.getResolution();
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    grid_map::Position position;
    map_.getPosition(*it, position);

    bool is_obstacle = false;
    for (const auto & person : people) {
      const double nearest_x = 
          std::clamp(person.x(), position.x() - res / 2, position.x() + res / 2);
      const double nearest_y = 
          std::clamp(person.y(), position.y() - res / 2, position.y() + res / 2);
      const double dx = nearest_x - person.x();
      const double dy = nearest_y - person.y();
      if (dx * dx + dy * dy <= params_.person_radius * params_.person_radius) {
        is_obstacle = true;
        break;
      }
    }

    if (is_obstacle) {
      map_.at("obstacle", *it) = map_.at("elevation", *it) + params_.person_height;
    } else {
      map_.at("obstacle", *it) = std::numeric_limits<double>::quiet_NaN();
    }
  }
}

}  // namespace offroad_terrain
