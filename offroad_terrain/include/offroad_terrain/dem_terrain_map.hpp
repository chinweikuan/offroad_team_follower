// The teacher's terrain map (ADR 0018, phase 2.e): the same robot-centric grid map as
// the one built from point clouds (terrain_mapper.hpp), computed from the DEM the world
// is made of, and with every person at their true position. The two maps then differ
// only in complete, exact data against partial, occluded data, the difference ADR 0011
// means to measure.
//
// The computation has no ROS dependency, so it can be tested on its own; the node in
// src/teacher_terrain_map_node.cpp reads the DEM, the robot's pose and the people, and
// publishes the map.
#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "grid_map_core/GridMap.hpp"
#include "offroad_terrain/slope_step.hpp"

namespace offroad_terrain
{

// A DEM as offroad_worlds stores it (offroad_worlds/dem.py): heights on a square grid
// `cell` m apart, covering length_x by length_y m centered on the origin. Row 0 is at
// y = +length_y / 2 and rows go toward -y; column 0 is at x = -length_x / 2 and columns
// go toward +x. So heights(r, c) is the height at
//   x = -length_x / 2 + c * cell,   y = length_y / 2 - r * cell,
// and heights has length_y / cell + 1 rows and length_x / cell + 1 columns.
struct DemGrid
{
  Eigen::MatrixXd heights;
  double length_x{0.0};
  double length_y{0.0};
  double cell{1.0};
};

// The height at (x, y), interpolated bilinearly between the four grid points around it,
// as offroad_worlds' DemTerrain.height does: Gazebo's terrain mesh is built from those
// heights, so this is the ground the robot drives on. Outside the grid, the point is
// clamped to its edge, as DemTerrain.height clamps.
//
// TO BE WRITTEN (phase 2.e). Tests: test/test_dem_terrain_map.cpp, DemHeight.*.
double demHeight(const DemGrid & dem, double x, double y);

struct DemTerrainMapParams
{
  // As the terrain map built from point clouds (config/terrain_map.yaml):
  // test/test_teacher_config.py checks that the two configurations agree.
  double resolution{0.15};  // m per cell
  double length_x{12.0};    // m, map size, centered on the robot
  double length_y{12.0};
  SlopeStepParams slope_step{2, 1, 2};
  // A person: a cylinder standing on the ground, as offroad_team's (team_node.py).
  double person_radius{0.25};  // m
  double person_height{1.7};   // m
};

class DemTerrainMap
{
public:
  DemTerrainMap(DemGrid dem, const DemTerrainMapParams & params, const std::string & frame_id);

  // Recomputes the whole map around the robot at (robot.x, robot.y), with people
  // standing at people[i] (x, y), all in the DEM's frame (odom, ADR 0006). Afterwards:
  //
  // - The map is centered on the robot as grid_map's move() centers it: cells stay on
  //   the same grid as when the map was made at (0, 0), so a cell here and a cell of the
  //   map from point clouds cover the same ground.
  // - "elevation" (m): demHeight() at the cell's center; NaN for a cell whose center is
  //   outside the DEM (|x| > length_x / 2 or |y| > length_y / 2), where there is no
  //   ground.
  // - "slope" (rad) and "step" (m): computeSlopeAndStep() with params.slope_step, the
  //   same computation as the map from point clouds.
  // - "obstacle" (m): for every cell that overlaps a person's circle, that is whose
  //   nearest point to the person's center is within person_radius of it, the cell's
  //   elevation plus person_height (the top of the person, as the map from point clouds
  //   keeps an obstacle's highest point); NaN elsewhere. A cell under a person keeps its
  //   elevation: the teacher knows the ground. People only on the previous call are
  //   gone.
  //
  // TO BE WRITTEN (phase 2.e). Tests: test/test_dem_terrain_map.cpp, DemTerrainMap.*.
  void update(const Eigen::Vector2d & robot, const std::vector<Eigen::Vector2d> & people);

  // Layers: elevation, slope, step, obstacle, which the costmap layer reads
  // (offroad_costmap).
  const grid_map::GridMap & map() const {return map_;}

private:
  DemGrid dem_;
  DemTerrainMapParams params_;
  grid_map::GridMap map_;
};

}  // namespace offroad_terrain
