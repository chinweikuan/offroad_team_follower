#include "offroad_terrain/terrain_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "grid_map_core/iterators/GridMapIterator.hpp"
#include "offroad_terrain/slope_step.hpp"

namespace offroad_terrain
{

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
}

TerrainMapper::TerrainMapper(const TerrainMapperParams & params, const std::string & frame_id)
: params_(params),
  map_({"elevation", "slope", "step", "drop", "seen", "obstacle", "obstacle_seen", "scan_min",
      "scan_max"})
{
  map_.setFrameId(frame_id);
  map_.setGeometry(
    grid_map::Length(params_.length_x, params_.length_y), params_.resolution,
    grid_map::Position(0.0, 0.0));
  map_.setBasicLayers({"elevation"});
}

void TerrainMapper::update(
  const std::vector<Eigen::Vector3f> & points, const Eigen::Vector3d & sensor_origin,
  const Eigen::Vector3d & robot, double time)
{
  if (time_origin_ < 0.0) {
    time_origin_ = time;  // keep "seen" times small enough for float precision
  }
  // Keep cells observed by earlier scans: one scan covers the ground only sparsely.
  map_.move(grid_map::Position(robot.x(), robot.y()));
  // Store cells in geometric order, so a cell's neighbors in the layer matrices are its
  // neighbors on the ground (the obstacle classifier looks at windows of cells).
  map_.convertToDefaultStartIndex();
  map_["scan_min"].setConstant(kNaN);
  map_["scan_max"].setConstant(kNaN);

  // Sum and count of each cell's points in this scan, for the mean height.
  grid_map::Matrix sum = grid_map::Matrix::Zero(map_["scan_max"].rows(), map_["scan_max"].cols());
  grid_map::Matrix count = sum;
  std::vector<Eigen::Vector3f> ray_ends;
  size_t finite = 0;
  for (const Eigen::Vector3f & p : points) {
    if (!p.allFinite()) {
      continue;
    }
    if (params_.drop_ray_stride > 0 &&
      finite++ % static_cast<size_t>(params_.drop_ray_stride) == 0)
    {
      ray_ends.push_back(p);
    }
    const double relative_z = p.z() - robot.z();
    if (relative_z < params_.min_relative_z || relative_z > params_.max_relative_z) {
      continue;
    }
    if (std::hypot(p.x() - robot.x(), p.y() - robot.y()) < params_.self_filter_radius) {
      continue;
    }
    grid_map::Index index;
    if (!map_.getIndex(grid_map::Position(p.x(), p.y()), index)) {
      continue;
    }
    float & low = map_.at("scan_min", index);
    float & high = map_.at("scan_max", index);
    low = std::isnan(low) ? p.z() : std::min(low, p.z());
    high = std::isnan(high) ? p.z() : std::max(high, p.z());
    sum(index(0), index(1)) += p.z();
    count(index(0), index(1)) += 1.0f;
  }

  // Known issue #4: a person used to become a tall block of terrain. Cells that rise far
  // above the local ground now go to the obstacle layer instead of the elevation.
  const ObstacleMask obstacle =
    classifyObstacleCells(map_["scan_min"], map_["scan_max"], params_.obstacle);

  // Cells seen in this scan are overwritten; cells not seen for too long are cleared.
  const float now = static_cast<float>(time - time_origin_);
  grid_map::Matrix & elevation = map_["elevation"];
  grid_map::Matrix & seen = map_["seen"];
  grid_map::Matrix & obstacle_height = map_["obstacle"];
  grid_map::Matrix & obstacle_seen = map_["obstacle_seen"];
  const grid_map::Matrix & scan_max = map_["scan_max"];
  for (Eigen::Index r = 0; r < elevation.rows(); ++r) {
    for (Eigen::Index c = 0; c < elevation.cols(); ++c) {
      if (obstacle(r, c)) {
        // Keep the cell's last terrain height: the ground under a person is unknown.
        obstacle_height(r, c) = scan_max(r, c);
        obstacle_seen(r, c) = now;
        continue;
      }
      if (!std::isnan(scan_max(r, c))) {
        elevation(r, c) = params_.cell_height_mean ? sum(r, c) / count(r, c) : scan_max(r, c);
        seen(r, c) = now;
        obstacle_height(r, c) = kNaN;       // seen free again: whoever stood here left
        obstacle_seen(r, c) = kNaN;
        continue;
      }
      if (!std::isnan(seen(r, c)) && now - seen(r, c) > params_.max_cell_age) {
        elevation(r, c) = kNaN;
        seen(r, c) = kNaN;
      }
      if (!std::isnan(obstacle_seen(r, c)) && now - obstacle_seen(r, c) > params_.obstacle_max_age) {
        obstacle_height(r, c) = kNaN;
        obstacle_seen(r, c) = kNaN;
      }
    }
  }

  computeSlopeAndStep(
    map_, {params_.neighbor_cells, params_.step_cells, params_.slope_window_cells});
  computeDrops(sensor_origin, ray_ends);
}

// Ground right past a ledge is hidden behind its edge, so no step is observed there.
// But a ray that passed over an unobserved cell bounds that cell's ground from above;
// a bound well below the last ground the same ray passed means a drop.
void TerrainMapper::computeDrops(
  const Eigen::Vector3d & origin, const std::vector<Eigen::Vector3f> & ray_ends)
{
  map_["drop"].setConstant(0.0f);
  const double resolution = params_.resolution;
  const double step_len = resolution * 0.5;
  const double min_fall_per_m = std::tan(params_.drop_min_slope);
  for (const Eigen::Vector3f & end : ray_ends) {
    const Eigen::Vector3d d = end.cast<double>() - origin;
    const double horizontal = std::hypot(d.x(), d.y());
    // Stop a cell short of the hit so the ray's own end does not count.
    const int samples = static_cast<int>((horizontal - resolution) / step_len);
    float last_ground = kNaN;
    double last_ground_s = 0.0;
    grid_map::Index last_index(-1, -1);
    for (int k = 1; k < samples; ++k) {
      const double s = k * step_len / horizontal;
      const grid_map::Position p(origin.x() + s * d.x(), origin.y() + s * d.y());
      grid_map::Index index;
      if (!map_.getIndex(p, index) || (index == last_index).all()) {
        continue;
      }
      last_index = index;
      const float ray_z = static_cast<float>(origin.z() + s * d.z());
      const float ground = map_.at("elevation", index);
      if (!std::isnan(ground)) {
        last_ground = map_.at("step", index) < params_.drop_ground_max_step ? ground : kNaN;
        last_ground_s = k * step_len;
      } else if (!std::isnan(last_ground) && k * step_len - last_ground_s <= params_.drop_max_gap) {
        const double fall = last_ground - ray_z;
        const double gap = std::max(k * step_len - last_ground_s, resolution);
        if (fall / gap >= min_fall_per_m) {
          float & drop = map_.at("drop", index);
          drop = std::max(drop, static_cast<float>(fall));
        }
      }
    }
  }
  // Feed drops into the step layer, which the costmap thresholds.
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    float & step = map_.at("step", *it);
    step = std::max(step, map_.at("drop", *it));
  }
}

}  // namespace offroad_terrain
