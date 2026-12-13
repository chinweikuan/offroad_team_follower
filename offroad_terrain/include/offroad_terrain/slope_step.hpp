// Slope and step of an elevation map, shared by the terrain map built from point clouds
// (terrain_mapper.hpp) and the teacher's map built from the DEM (ADR 0018): the two maps
// must differ only in their data, not in how slope and step are computed.
#pragma once

#include "grid_map_core/GridMap.hpp"

namespace offroad_terrain
{

struct SlopeStepParams
{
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
};

// Sets the "slope" (rad) and "step" (m) layers of map from its "elevation" layer, at
// every cell with an elevation; 0 elsewhere. Cells without an elevation (NaN) are
// unobserved and left out of their neighbors' slope and step. The map must have the
// three layers.
void computeSlopeAndStep(grid_map::GridMap & map, const SlopeStepParams & params);

}  // namespace offroad_terrain
