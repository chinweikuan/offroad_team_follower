#include "offroad_terrain/slope_step.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/LU>

namespace offroad_terrain
{

namespace
{

// The map's cells in geometric order (default start index): cell (r, c) lies at
// +i * resolution in x and +j * resolution in y from cell (r + i, c + j). Reading the
// matrix by index replaces a lookup of the layer by name and of the cell by position for
// every neighbor, which took most of the terrain map's time per scan (ADR 0024).
class Elevation
{
public:
  explicit Elevation(const grid_map::Matrix & m)
  : m_(m) {}

  bool inside(Eigen::Index r, Eigen::Index c) const
  {
    return r >= 0 && r < m_.rows() && c >= 0 && c < m_.cols();
  }

  // The elevation i cells along x and j along y from cell (r, c): false outside the map
  // or where none was observed.
  bool at(Eigen::Index r, Eigen::Index c, int i, int j, float & z) const
  {
    if (!inside(r - i, c - j)) {
      return false;
    }
    z = m_(r - i, c - j);
    return !std::isnan(z);
  }

private:
  const grid_map::Matrix & m_;
};

// Nearest observed elevation within neighbor_cells along (dx, dy); returns the
// distance in cells, or 0 if none.
int nearestAlong(
  const Elevation & elevation, const SlopeStepParams & params, Eigen::Index r,
  Eigen::Index c, int dx, int dy, float & z_out)
{
  for (int k = 1; k <= params.neighbor_cells; ++k) {
    if (!elevation.inside(r - dx * k, c - dy * k)) {
      return 0;
    }
    float z = 0.0f;
    if (elevation.at(r, c, dx * k, dy * k, z)) {
      z_out = z;
      return k;
    }
  }
  return 0;
}

double gradientAlong(
  const Elevation & elevation, const SlopeStepParams & params, double res, Eigen::Index r,
  Eigen::Index c, float z0, int dx, int dy)
{
  float z_pos = 0.0f;
  float z_neg = 0.0f;
  const int k_pos = nearestAlong(elevation, params, r, c, dx, dy, z_pos);
  const int k_neg = nearestAlong(elevation, params, r, c, -dx, -dy, z_neg);
  if (k_pos && k_neg) {
    return (z_pos - z_neg) / ((k_pos + k_neg) * res);
  }
  if (k_pos) {
    return (z_pos - z0) / (k_pos * res);
  }
  if (k_neg) {
    return (z0 - z_neg) / (k_neg * res);
  }
  return 0.0;
}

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

void computeSlopeAndStep(grid_map::GridMap & map, const SlopeStepParams & params)
{
  map.convertToDefaultStartIndex();
  grid_map::Matrix & slope_layer = map["slope"];
  grid_map::Matrix & step_layer = map["step"];
  slope_layer.setConstant(0.0f);
  step_layer.setConstant(0.0f);
  const Elevation elevation(map["elevation"]);
  const grid_map::Matrix & heights = map["elevation"];
  const int n = params.step_cells;
  const int w = params.slope_window_cells;
  const double res = map.getResolution();
  std::vector<double> rise_x;
  std::vector<double> rise_y;
  for (Eigen::Index c = 0; c < heights.cols(); ++c) {
    for (Eigen::Index r = 0; r < heights.rows(); ++r) {
      const float z0 = heights(r, c);
      if (!std::isfinite(z0)) {
        continue;
      }
      const auto height = [&](int i, int j, float & z) {return elevation.at(r, c, i, j, z);};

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
            slope_layer(r, c) = static_cast<float>(std::atan(std::hypot(plane(1), plane(2))));
            fitted = true;
          }
        }
        if (rise_x.size() >= kMinDifferences && rise_y.size() >= kMinDifferences) {
          gx = median(rise_x);
          gy = median(rise_y);
        }
      }
      if (!fitted) {
        const double dz_dx = gradientAlong(elevation, params, res, r, c, z0, 1, 0);
        const double dz_dy = gradientAlong(elevation, params, res, r, c, z0, 0, 1);
        slope_layer(r, c) = static_cast<float>(std::atan(std::hypot(dz_dx, dz_dy)));
      }

      // Largest height difference to any observed cell within n cells, less the local
      // rise: a ledge taller than the wheel radius is impassable whatever its average
      // slope. Kept to adjacent cells, so that ordinary slopes do not add up to a step.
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
      step_layer(r, c) = step;
    }
  }
}

}  // namespace offroad_terrain
