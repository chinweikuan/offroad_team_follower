#include "offroad_costmap/terrain_costmap_layer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "grid_map_ros/GridMapRosConverter.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace offroad_costmap
{

namespace
{
const char * const kLayers[] = {"elevation", "slope", "step", "obstacle"};
}  // namespace

void TerrainCostmapLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TerrainCostmapLayer: the costmap node is gone");
  }
  const CostParams defaults;
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("grid_map_topic", rclcpp::ParameterValue(std::string("/terrain/grid_map")));
  declareParameter("slope_start_deg", rclcpp::ParameterValue(defaults.slope_start / kRadPerDeg));
  declareParameter(
    "slope_lethal_deg", rclcpp::ParameterValue(defaults.slope_lethal / kRadPerDeg));
  declareParameter("lethal_step_m", rclcpp::ParameterValue(defaults.lethal_step));

  enabled_ = node->get_parameter(getFullName("enabled")).as_bool();
  const std::string topic = node->get_parameter(getFullName("grid_map_topic")).as_string();
  params_.slope_start =
    node->get_parameter(getFullName("slope_start_deg")).as_double() * kRadPerDeg;
  params_.slope_lethal =
    node->get_parameter(getFullName("slope_lethal_deg")).as_double() * kRadPerDeg;
  params_.lethal_step = node->get_parameter(getFullName("lethal_step_m")).as_double();
  validate(params_);  // throws, and the costmap fails to configure

  subscription_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
    topic, rclcpp::QoS(1),
    [this](const grid_map_msgs::msg::GridMap::ConstSharedPtr & msg) {onGridMap(msg);});
  current_ = true;
  RCLCPP_INFO(
    logger_, "%s: terrain from %s; slope cost from %.1f deg, lethal from %.1f deg; "
    "lethal step %.2f m", name_.c_str(), topic.c_str(), params_.slope_start / kRadPerDeg,
    params_.slope_lethal / kRadPerDeg, params_.lethal_step);
}

void TerrainCostmapLayer::onGridMap(const grid_map_msgs::msg::GridMap::ConstSharedPtr & msg)
{
  auto map = std::make_shared<grid_map::GridMap>();
  if (!grid_map::GridMapRosConverter::fromMessage(*msg, *map)) {
    RCLCPP_WARN(logger_, "%s: could not convert the terrain map", name_.c_str());
    return;
  }
  for (const char * layer : kLayers) {
    if (!map->exists(layer)) {
      RCLCPP_WARN(logger_, "%s: the terrain map has no '%s' layer", name_.c_str(), layer);
      return;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  terrain_ = std::move(map);
}

void TerrainCostmapLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  std::shared_ptr<const grid_map::GridMap> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map = terrain_;
  }
  std::optional<Box> area;
  if (map) {
    const grid_map::Position & center = map->getPosition();
    const grid_map::Length & length = map->getLength();
    area = Box{
      center.x() - length.x() / 2, center.y() - length.y() / 2,
      center.x() + length.x() / 2, center.y() + length.y() / 2};
  }
  for (const auto & box : {last_area_, area}) {
    if (box) {
      *min_x = std::min(*min_x, box->min_x);
      *min_y = std::min(*min_y, box->min_y);
      *max_x = std::max(*max_x, box->max_x);
      *max_y = std::max(*max_y, box->max_y);
    }
  }
  last_area_ = area;
}

void TerrainCostmapLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  std::shared_ptr<const grid_map::GridMap> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map = terrain_;
  }
  if (!map) {
    return;
  }
  const std::string & frame = layered_costmap_->getGlobalFrameID();
  if (map->getFrameId() != frame) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "%s: terrain map in frame '%s', costmap in '%s'; skipped",
      name_.c_str(), map->getFrameId().c_str(), frame.c_str());
    return;
  }

  const grid_map::Matrix & elevation = (*map)["elevation"];
  const grid_map::Matrix & slope = (*map)["slope"];
  const grid_map::Matrix & step = (*map)["step"];
  const grid_map::Matrix & obstacle = (*map)["obstacle"];
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx = 0.0;
      double wy = 0.0;
      master_grid.mapToWorld(i, j, wx, wy);
      grid_map::Index index;
      if (!map->getIndex(grid_map::Position(wx, wy), index)) {
        continue;
      }
      const int r = index(0);
      const int c = index(1);
      const TerrainCell cell{
        !std::isnan(elevation(r, c)), slope(r, c), step(r, c), obstacle(r, c)};
      const std::optional<unsigned char> cost = terrainCost(cell, params_);
      if (cost) {
        // Keep the highest cost of all layers, but 255 (no information, the starting
        // value when the costmap tracks unknown space) is no cost: replace it.
        const unsigned char old = master_grid.getCost(i, j);
        master_grid.setCost(
          i, j, old == nav2_costmap_2d::NO_INFORMATION ? *cost : std::max(old, *cost));
      }
    }
  }
}

void TerrainCostmapLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  terrain_.reset();
  last_area_.reset();
}

}  // namespace offroad_costmap

PLUGINLIB_EXPORT_CLASS(offroad_costmap::TerrainCostmapLayer, nav2_costmap_2d::Layer)
