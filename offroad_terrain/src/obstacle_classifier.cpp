#include "offroad_terrain/obstacle_classifier.hpp"

#include <algorithm>  // for std::min, std::max
#include <cmath>  // for std::isnan
#include <limits>  // for std::numeric_limits
#include <stdexcept>

namespace offroad_terrain
{

ObstacleMask classifyObstacleCells(
  const CellHeights & min_z, const CellHeights & max_z, const ObstacleParams & params)
{
  // Input check
  // different shapes
  if (min_z.rows() != max_z.rows() || min_z.cols() != max_z.cols())
  {
    throw std::invalid_argument("min_z and max_z must have the same shape");
  }
  // negative ground_radius_cells
  if (params.ground_radius_cells < 0)
  {
    throw std::invalid_argument("ground_radius_cells must be a non-negative integer");
  }
  // negative or NaN obstacle_height
  if (params.obstacle_height < 0.0f || std::isnan(params.obstacle_height))
  {
    throw std::invalid_argument("obstacle_height must be a non-negative number");
  }

  // Compute the local ground height for each cell
  CellHeights local_ground = CellHeights::Constant(
    min_z.rows(), min_z.cols(), std::numeric_limits<float>::infinity());

  for (int r = 0; r < min_z.rows(); ++r)
  {
    for (int c = 0; c < min_z.cols(); ++c)
    {
      // Skip unobserved cells which are not obstacles
      // local_ground will remain infinity for these cells
      if (std::isnan(min_z(r, c)) || std::isnan(max_z(r, c)))
      {
        continue;
      }

      // Determine the local ground height
      for (int dr = -params.ground_radius_cells; dr <= params.ground_radius_cells; ++dr)
      {
        for (int dc = -params.ground_radius_cells; dc <= params.ground_radius_cells; ++dc)
        {
          int w_r = r + dr;
          int w_c = c + dc;
          if (w_r >= 0 && w_r < min_z.rows() && w_c >= 0 && w_c < min_z.cols())
          {
            if (!std::isnan(min_z(w_r, w_c)))
            {
              local_ground(r, c) = std::min(local_ground(r, c), min_z(w_r, w_c));
            }
          }
        }
      }
    }
  }

  // Check if the cell is an obstacle
  ObstacleMask obstacle_mask = ObstacleMask::Constant(min_z.rows(), min_z.cols(), false);
  for (int r = 0; r < min_z.rows(); ++r)
  {
    for (int c = 0; c < min_z.cols(); ++c)
    {
      if (max_z(r, c) - local_ground(r, c) > params.obstacle_height)
      {
        obstacle_mask(r, c) = true;
      }
    }
  }

  return obstacle_mask;
}

}  // namespace offroad_terrain
