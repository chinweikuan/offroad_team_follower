// Nav2 costmap layer that turns the terrain map (/terrain/grid_map) into costs.
//
// Ported from ros2_offroad_follower, which read only slope and step. This version also
// reads the obstacle layer (people, trees), leaves unseen cells to Nav2, and keeps the
// rules in terrainCost (terrain_cost.hpp) so they can be unit tested.
#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "grid_map_core/GridMap.hpp"
#include "grid_map_msgs/msg/grid_map.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "offroad_costmap/terrain_cost.hpp"
#include "rclcpp/rclcpp.hpp"

namespace offroad_costmap
{

class TerrainCostmapLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override {return false;}

private:
  struct Box
  {
    double min_x, min_y, max_x, max_y;
  };

  void onGridMap(const grid_map_msgs::msg::GridMap::ConstSharedPtr & msg);

  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr subscription_;
  std::mutex mutex_;
  std::shared_ptr<const grid_map::GridMap> terrain_;  // the latest map, guarded by mutex_
  CostParams params_;
  // The area written in the last update. It is updated again next time, so cells the
  // terrain map has moved away from are cleared instead of keeping old costs.
  std::optional<Box> last_area_;
};

}  // namespace offroad_costmap
