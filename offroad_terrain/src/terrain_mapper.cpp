#include "offroad_terrain/terrain_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/LU>

#include "grid_map_core/iterators/GridMapIterator.hpp"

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

namespace
{
// The median of values, which it reorders.
double median(std::vector<double> & values)
{
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

constexpr int kMinPlaneCells = 6;      // observed cells for a plane
constexpr size_t kMinDifferences = 3;  // adjacent differences per axis for the local rise
}  // namespace

void TerrainMapper::computeSlopeAndStep()
{
  map_["slope"].setConstant(0.0f);
  map_["step"].setConstant(0.0f);
  const int n = params_.step_cells;
  const int w = params_.slope_window_cells;
  const double res = params_.resolution;
  std::vector<double> rise_x;
  std::vector<double> rise_y;
  for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
    const grid_map::Index index(*it);
    if (!map_.isValid(index, "elevation")) {
      continue;
    }
    const float z0 = map_.at("elevation", index);
    grid_map::Position position;
    map_.getPosition(index, position);
    const auto height = [&](int i, int j, float & z) {
        const grid_map::Position p(position.x() + i * res, position.y() + j * res);
        if (!map_.isInside(p)) {
          return false;
        }
        z = map_.atPosition("elevation", p);
        return !std::isnan(z);
      };

    // The local rise per cell along x and y, taken off height differences for the step.
    double gx = 0.0;
    double gy = 0.0;
    bool fitted = false;
    if (w > 0) {
      Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
      Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
      int count = 0;
      rise_x.clear();
      rise_y.clear();
      for (int i = -w; i <= w; ++i) {
        for (int j = -w; j <= w; ++j) {
          float z = 0.0f;
          if (!height(i, j, z)) {
            continue;
          }
          const Eigen::Vector3d row(1.0, i * res, j * res);
          normal += row * row.transpose();
          rhs += row * (z - z0);
          ++count;
          float next = 0.0f;
          if (i < w && height(i + 1, j, next)) {
            rise_x.push_back(next - z);
          }
          if (j < w && height(i, j + 1, next)) {
            rise_y.push_back(next - z);
          }
        }
      }
      if (count >= kMinPlaneCells) {
        const Eigen::FullPivLU<Eigen::Matrix3d> lu(normal);
        if (lu.rank() == 3) {
          const Eigen::Vector3d plane = lu.solve(rhs);
          map_.at("slope", index) =
            static_cast<float>(std::atan(std::hypot(plane(1), plane(2))));
          fitted = true;
        }
      }
      if (rise_x.size() >= kMinDifferences && rise_y.size() >= kMinDifferences) {
        gx = median(rise_x);
        gy = median(rise_y);
      }
    }
    if (!fitted) {
      const double dz_dx = gradientAlong(position, z0, 1, 0);
      const double dz_dy = gradientAlong(position, z0, 0, 1);
      map_.at("slope", index) = static_cast<float>(std::atan(std::hypot(dz_dx, dz_dy)));
    }

    // Largest height difference to any observed cell within n cells, less the local rise:
    // a ledge taller than the wheel radius is impassable whatever its average slope. Kept
    // to adjacent cells, so that ordinary slopes do not add up to a step.
    float step = 0.0f;
    for (int i = -n; i <= n; ++i) {
      for (int j = -n; j <= n; ++j) {
        float z = 0.0f;
        if ((i == 0 && j == 0) || !height(i, j, z)) {
          continue;
        }
        step = std::max(step, static_cast<float>(std::abs(z - z0 - gx * i - gy * j)));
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
