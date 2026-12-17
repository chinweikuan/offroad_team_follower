// The implementation of computeSlopeAndStep before it read the elevation matrix directly
// (ADR 0024), kept unchanged as a reference: test_slope_step.cpp checks that the two give
// the same slope and step on every cell.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/LU>

#include "grid_map_core/iterators/GridMapIterator.hpp"
#include "offroad_terrain/slope_step.hpp"

namespace offroad_terrain
{
namespace reference
{

// Nearest observed elevation within neighbor_cells along (dx, dy); returns the
// distance in cells, or 0 if none.
inline int nearestAlong(
  const grid_map::GridMap & map, const SlopeStepParams & params,
  const grid_map::Position & from, int dx, int dy, float & z_out)
{
  for (int k = 1; k <= params.neighbor_cells; ++k) {
    const grid_map::Position p(
      from.x() + dx * k * map.getResolution(), from.y() + dy * k * map.getResolution());
    if (!map.isInside(p)) {
      return 0;
    }
    const float z = map.atPosition("elevation", p);
    if (!std::isnan(z)) {
      z_out = z;
      return k;
    }
  }
  return 0;
}

inline double gradientAlong(
  const grid_map::GridMap & map, const SlopeStepParams & params,
  const grid_map::Position & position, float z0, int dx, int dy)
{
  float z_pos = 0.0f;
  float z_neg = 0.0f;
  const int k_pos = nearestAlong(map, params, position, dx, dy, z_pos);
  const int k_neg = nearestAlong(map, params, position, -dx, -dy, z_neg);
  if (k_pos && k_neg) {
    return (z_pos - z_neg) / ((k_pos + k_neg) * map.getResolution());
  }
  if (k_pos) {
    return (z_pos - z0) / (k_pos * map.getResolution());
  }
  if (k_neg) {
    return (z0 - z_neg) / (k_neg * map.getResolution());
  }
  return 0.0;
}

// The median of values, which it reorders.
inline double median(std::vector<double> & values)
{
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

constexpr int kMinPlaneCells = 6;      // observed cells for a plane
constexpr size_t kMinDifferences = 3;  // adjacent differences per axis for the local rise

inline void computeSlopeAndStep(grid_map::GridMap & map, const SlopeStepParams & params)
{
  map["slope"].setConstant(0.0f);
  map["step"].setConstant(0.0f);
  const int n = params.step_cells;
  const int w = params.slope_window_cells;
  const double res = map.getResolution();
  std::vector<double> rise_x;
  std::vector<double> rise_y;
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const grid_map::Index index(*it);
    if (!map.isValid(index, "elevation")) {
      continue;
    }
    const float z0 = map.at("elevation", index);
    grid_map::Position position;
    map.getPosition(index, position);
    const auto height = [&](int i, int j, float & z) {
        const grid_map::Position p(position.x() + i * res, position.y() + j * res);
        if (!map.isInside(p)) {
          return false;
        }
        z = map.atPosition("elevation", p);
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
          map.at("slope", index) =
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
      const double dz_dx = gradientAlong(map, params, position, z0, 1, 0);
      const double dz_dy = gradientAlong(map, params, position, z0, 0, 1);
      map.at("slope", index) = static_cast<float>(std::atan(std::hypot(dz_dx, dz_dy)));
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
    map.at("step", index) = step;
  }
}

}  // namespace reference
}  // namespace offroad_terrain
