// Which cells of a scan hold obstacles (people, trees, rocks) rather than terrain.
//
// Known issue #4 of ros2_offroad_follower: each cell kept its highest point, so a person
// became a tall block of terrain and stayed there after walking away. TerrainMapper now
// asks this classifier which cells are obstacles; those go to a short-lived obstacle
// layer instead of the elevation.
//
// Cells, not points, are classified: if only the points high above the ground were
// removed, a person's lower legs would stay in the terrain as a 0.5 m block.
#pragma once

#include <Eigen/Core>

namespace offroad_terrain
{

using CellHeights = Eigen::MatrixXf;  // one value per cell, NaN where nothing was seen
using ObstacleMask = Eigen::Matrix<bool, Eigen::Dynamic, Eigen::Dynamic>;

struct ObstacleParams
{
  // A cell is an obstacle if its highest point is more than this above the local
  // ground, in meters.
  float obstacle_height{0.5f};
  // The local ground of a cell is the lowest point within this many cells of it, in
  // both directions (a square window), including the cell itself.
  int ground_radius_cells{3};
};

// Classify the cells of one scan.
//
// min_z, max_z: the lowest and highest point seen in each cell in this scan; NaN where
//   the scan saw nothing. Both have the same shape. Rows and columns are cell indices;
//   the cell size does not matter here.
//
// Returns a mask of the same shape: true where the cell is an obstacle.
//
// Requirements (test/test_obstacle_classifier.cpp checks each one):
// - A cell with nothing seen (NaN) is not an obstacle.
// - The local ground of a cell is the lowest min_z among the observed cells within
//   ground_radius_cells of it (rows and columns), including itself. Unobserved cells do
//   not count. The window stops at the edges of the grid.
// - A cell is an obstacle if its max_z is more than obstacle_height above its local
//   ground (strictly more).
// - min_z and max_z of different shapes, a negative ground_radius_cells or a negative
//   obstacle_height throw std::invalid_argument.
ObstacleMask classifyObstacleCells(
  const CellHeights & min_z, const CellHeights & max_z, const ObstacleParams & params);

}  // namespace offroad_terrain
