// Robot-centric terrain map built from point clouds: elevation, slope, step and drop.
//
// The computation has no ROS dependency, so it can be tested on its own; the node in
// src/terrain_map_node.cpp handles messages and TF. Ported from ros2_offroad_follower
// (offroad_costmap_plugins/src/terrain_grid_map_node.cpp).
#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "grid_map_core/GridMap.hpp"
#include "offroad_terrain/obstacle_classifier.hpp"

namespace offroad_terrain
{

struct TerrainMapperParams
{
  double resolution{0.15};      // m per cell
  double length_x{12.0};        // m, map size, centered on the robot
  double length_y{12.0};
  // Points are kept only within this height band relative to the robot's base
  // (base_footprint, on the ground). Relative, so the map works at any elevation.
  double min_relative_z{-3.0};
  double max_relative_z{2.5};
  // Points this close to the robot horizontally are its own body, not terrain.
  double self_filter_radius{0.45};
  // A terrain cell's height from one scan: the highest of its points, or their mean.
  // The highest keeps a small rock that covers part of a cell; the mean varies less when a
  // scan covers only part of a cell on a slope.
  bool cell_height_mean{false};
  // Cells not observed for this long are forgotten.
  double max_cell_age{10.0};
  // Cells whose points rise far above the local ground are obstacles, not terrain
  // (obstacle_classifier.hpp). They are forgotten sooner, since people move.
  ObstacleParams obstacle;
  double obstacle_max_age{3.0};
  // Slope looks this many cells out for the nearest observed neighbor.
  int neighbor_cells{2};
  // Step compares a cell with the cells this close. One cell: over 0.15 m (0.21 m
  // diagonally), a smooth slope rises 0.15 m, the lethal step, only at about 35 degrees,
  // above the 30 degree lethal slope (ADR 0015).
  int step_cells{1};
  // Slope and step against the local slope (ADR 0019), over a window of this many cells
  // on each side; 0 uses the nearest neighbors and raw height differences instead. Each
  // cell's height is off by a few centimeters where a scan covers only part of it, the
  // same way scan after scan, and on a 28 degree slope adjacent cells already differ by
  // 0.11 m: raw differences then made false 0.15 m steps and slopes of 35 to 42 degrees.
  // The slope is the least-squares plane of the window; the step is what is left of a
  // height difference once the local rise is taken off, the rise being the median of
  // the window's adjacent differences, which a ledge cannot pull as it pulls a plane.
  int slope_window_cells{0};
  // Drop-off detection: trace every Nth sensor ray (0 disables it).
  int drop_ray_stride{3};
  // Only cells with a local step below this count as ground at a drop's near edge.
  double drop_ground_max_step{0.1};
  // Ignore unobserved cells farther than this past the last ground a ray crossed.
  double drop_max_gap{1.5};
  // An occluded stretch counts as a drop only if the ground must fall at least this
  // steeply (rad) to stay below the ray.
  double drop_min_slope{0.42};
};

class TerrainMapper
{
public:
  TerrainMapper(const TerrainMapperParams & params, const std::string & frame_id);

  // Add one scan. Points, the sensor origin and the robot base are in the map frame;
  // time is in seconds.
  void update(
    const std::vector<Eigen::Vector3f> & points, const Eigen::Vector3d & sensor_origin,
    const Eigen::Vector3d & robot, double time);

  // Layers: elevation (m), slope (rad), step (m, includes drops), drop (m), seen (s),
  // obstacle (m, highest point of an obstacle cell), obstacle_seen (s).
  const grid_map::GridMap & map() const {return map_;}

private:
  int nearestAlong(const grid_map::Position & from, int dx, int dy, float & z_out) const;
  double gradientAlong(const grid_map::Position & position, float z0, int dx, int dy) const;
  void computeSlopeAndStep();
  void computeDrops(
    const Eigen::Vector3d & origin, const std::vector<Eigen::Vector3f> & ray_ends);

  TerrainMapperParams params_;
  grid_map::GridMap map_;
  double time_origin_{-1.0};
};

}  // namespace offroad_terrain
