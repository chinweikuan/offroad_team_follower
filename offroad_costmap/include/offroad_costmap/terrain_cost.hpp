// The Nav2 cost of one terrain map cell: how much the planner should avoid it.
//
// Kept apart from the costmap plugin, without ROS, so the rules can be unit tested. The
// thresholds and their reasons are in docs/adr/0007-traversability-thresholds.md.
#pragma once

#include <optional>

namespace offroad_costmap
{

// Nav2 cost values (nav2_costmap_2d/cost_values.hpp), repeated here so this header
// does not depend on Nav2:
//   0        free
//   1..252   passable, the higher the less wanted
//   253      inscribed: the robot's center here means a collision
//   254      lethal: never enter
//   255      no information
constexpr unsigned char kFree = 0;
constexpr unsigned char kMaxPassable = 252;
constexpr unsigned char kLethal = 254;

struct TerrainCell
{
  // Whether the terrain map has seen the ground in this cell (its elevation is valid).
  bool observed{false};
  float slope{0.0f};     // rad; NaN where it cannot be computed (e.g. at the map edge)
  float step{0.0f};      // m; largest height difference to a neighbor, including drops
  float obstacle{0.0f};  // m; height of an obstacle in this cell, NaN if there is none
};

constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;

struct CostParams
{
  double slope_start{10.0 * kRadPerDeg};   // rad; gentler slopes are free
  // ADR 0016: 35 degrees, for a stand-in that holds 40 (ADR 0015: 30; ADR 0007: 25).
  // ADR 0015: 0.15 m (ADR 0007's 0.1 m blocked the trail).
  double slope_lethal{35.0 * kRadPerDeg};  // rad; this steep or steeper is lethal
  double lethal_step{0.15};     // m; a step this high or higher is lethal
};

// Throws std::invalid_argument unless 0 <= slope_start < slope_lethal and
// lethal_step > 0.
void validate(const CostParams & params);

// The cost of a cell, or std::nullopt to leave the costmap unchanged there.
//
// Rules, in order:
// 1. An obstacle (obstacle not NaN) is lethal, observed or not: the ground under a
//    person is often hidden.
// 2. A step >= lethal_step is lethal, observed or not: drops behind an edge are
//    inferred for cells whose ground is hidden, and fed into the step layer.
// 3. Any other unobserved cell: std::nullopt (unknown is left to Nav2; see the README).
// 4. A slope >= slope_lethal is lethal.
// 5. A slope above slope_start costs 1..kMaxPassable, rising linearly with the slope
//    and never 0, so the planner prefers gentler ground.
// 6. Otherwise free. A NaN slope or step counts as 0.
std::optional<unsigned char> terrainCost(const TerrainCell & cell, const CostParams & params);

}  // namespace offroad_costmap
