#include "offroad_terrain/terrain_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "grid_map_core/iterators/GridMapIterator.hpp"

namespace offroad_terrain
{

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
}

TerrainMapper::TerrainMapper(const TerrainMapperParams & params, const std::string & frame_id)
: params_(params), map_({"elevation", "slope", "step", "drop", "scan", "seen"})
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
  map_["scan"].setConstant(kNaN);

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
    // Highest point in the cell. A person or a tree therefore becomes terrain
    // (known issue #4, handled in phase 0.6c2).
    float & cell = map_.at("scan", index);
    cell = std::isnan(cell) ? p.z() : std::max(cell, p.z());
  }

  // Cells hit by this scan are overwritten; cells not seen for too long are cleared.
  const float now = static_cast<float>(time - time_origin_);
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    const float scan_z = map_.at("scan", *it);
    float & seen = map_.at("seen", *it);
    if (!std::isnan(scan_z)) {
      map_.at("elevation", *it) = scan_z;
      seen = now;
    } else if (!std::isnan(seen) && now - seen > params_.max_cell_age) {
      map_.at("elevation", *it) = kNaN;
      seen = kNaN;
    }
  }

  computeSlopeAndStep();
  computeDrops(sensor_origin, ray_ends);
}

// Nearest observed elevation within neighbor_cells along (dx, dy); returns the
// distance in cells, or 0 if none.
int TerrainMapper::nearestAlong(
  const grid_map::Position & from, int dx, int dy, float & z_out) const
{
  for (int k = 1; k <= params_.neighbor_cells; ++k) {
    const grid_map::Position p(
      from.x() + dx * k * params_.resolution, from.y() + dy * k * params_.resolution);
    if (!map_.isInside(p)) {
      return 0;
    }
    const float z = map_.atPosition("elevation", p);
    if (!std::isnan(z)) {
      z_out = z;
      return k;
    }
  }
  return 0;
}

double TerrainMapper::gradientAlong(
  const grid_map::Position & position, float z0, int dx, int dy) const
{
  float z_pos = 0.0f;
  float z_neg = 0.0f;
  const int k_pos = nearestAlong(position, dx, dy, z_pos);
  const int k_neg = nearestAlong(position, -dx, -dy, z_neg);
  if (k_pos && k_neg) {
    return (z_pos - z_neg) / ((k_pos + k_neg) * params_.resolution);
  }
  if (k_pos) {
    return (z_pos - z0) / (k_pos * params_.resolution);
  }
  if (k_neg) {
    return (z0 - z_neg) / (k_neg * params_.resolution);
  }
  return 0.0;
}

void TerrainMapper::computeSlopeAndStep()
{
  map_["slope"].setConstant(0.0f);
  map_["step"].setConstant(0.0f);
  const int n = params_.neighbor_cells;
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    const grid_map::Index index(*it);
    if (!map_.isValid(index, "elevation")) {
      continue;
    }
    const float z0 = map_.at("elevation", index);
    grid_map::Position position;
    map_.getPosition(index, position);

    const double dz_dx = gradientAlong(position, z0, 1, 0);
    const double dz_dy = gradientAlong(position, z0, 0, 1);
    map_.at("slope", index) = static_cast<float>(std::atan(std::hypot(dz_dx, dz_dy)));

    // Largest height difference to any observed cell within n cells: a ledge taller
    // than the wheel radius is impassable whatever its average slope.
    float step = 0.0f;
    for (int i = -n; i <= n; ++i) {
      for (int j = -n; j <= n; ++j) {
        if (i == 0 && j == 0) {
          continue;
        }
        const grid_map::Position p(
          position.x() + i * params_.resolution, position.y() + j * params_.resolution);
        if (!map_.isInside(p)) {
          continue;
        }
        const float z = map_.atPosition("elevation", p);
        if (!std::isnan(z)) {
          step = std::max(step, std::abs(z - z0));
        }
      }
    }
    map_.at("step", index) = step;
  }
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
