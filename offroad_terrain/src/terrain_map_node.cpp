// ROS wrapper around TerrainMapper: point clouds in, grid map out.
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "grid_map_msgs/msg/grid_map.hpp"
#include "grid_map_ros/GridMapRosConverter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "offroad_terrain/terrain_mapper.hpp"

namespace offroad_terrain
{

class TerrainMapNode : public rclcpp::Node
{
public:
  TerrainMapNode()
  : Node("terrain_map_node")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/terrain_camera/points");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/terrain/grid_map");
    const auto cloud_topic = declare_parameter<std::string>(
      "elevation_cloud_topic", "/terrain/elevation_points");
    const auto obstacle_topic = declare_parameter<std::string>(
      "obstacle_cloud_topic", "/terrain/obstacle_points");
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
    tf_timeout_ = declare_parameter<double>("tf_timeout_sec", 0.2);

    TerrainMapperParams p;
    p.resolution = declare_parameter<double>("resolution", p.resolution);
    p.length_x = declare_parameter<double>("map_length_x", p.length_x);
    p.length_y = declare_parameter<double>("map_length_y", p.length_y);
    p.min_relative_z = declare_parameter<double>("min_relative_z", p.min_relative_z);
    p.max_relative_z = declare_parameter<double>("max_relative_z", p.max_relative_z);
    p.self_filter_radius = declare_parameter<double>("self_filter_radius", p.self_filter_radius);
    const std::string cell_height = declare_parameter<std::string>("cell_height", "max");
    if (cell_height != "max" && cell_height != "mean") {
      throw std::invalid_argument("cell_height must be max or mean, not " + cell_height);
    }
    p.cell_height_mean = cell_height == "mean";
    p.max_cell_age = declare_parameter<double>("max_cell_age_sec", p.max_cell_age);
    p.neighbor_cells = declare_parameter<int>("neighbor_cells", p.neighbor_cells);
    p.step_cells = declare_parameter<int>("step_cells", p.step_cells);
    p.slope_window_cells = declare_parameter<int>("slope_window_cells", p.slope_window_cells);
    p.drop_ray_stride = declare_parameter<int>("drop_ray_stride", p.drop_ray_stride);
    p.drop_ground_max_step = declare_parameter<double>("drop_ground_max_step", p.drop_ground_max_step);
    p.drop_max_gap = declare_parameter<double>("drop_max_gap", p.drop_max_gap);
    p.drop_min_slope = declare_parameter<double>("drop_min_slope_rad", p.drop_min_slope);
    p.obstacle.obstacle_height = static_cast<float>(
      declare_parameter<double>("obstacle_height", p.obstacle.obstacle_height));
    p.obstacle.ground_radius_cells =
      declare_parameter<int>("obstacle_ground_radius_cells", p.obstacle.ground_radius_cells);
    p.obstacle_max_age = declare_parameter<double>("obstacle_max_age_sec", p.obstacle_max_age);
    mapper_ = std::make_unique<TerrainMapper>(p, map_frame_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(output_topic, 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic, 10);
    obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(obstacle_topic, 10);
    // Reliable (ADR 0024): best effort lost about 60 % of the clouds (19,200 points each)
    // when the simulation ran faster than real time, and the map then lagged the people
    // walking ahead by up to 1.7 s.
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, rclcpp::SensorDataQoS().reliable(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(*msg);});
    RCLCPP_INFO(
      get_logger(), "%s -> %s in %s, %.2f m cells, %.1f x %.1f m", input_topic.c_str(),
      output_topic.c_str(), map_frame_.c_str(), p.resolution, p.length_x, p.length_y);
  }

private:
  bool lookup(const std::string & source, const rclcpp::Time & stamp, Eigen::Isometry3d & out)
  {
    try {
      out = tf2::transformToEigen(tf_buffer_->lookupTransform(
          map_frame_, source, stamp, rclcpp::Duration::from_seconds(tf_timeout_)));
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "TF %s <- %s: %s", map_frame_.c_str(),
        source.c_str(), ex.what());
      return false;
    }
  }

  void onCloud(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    if (cloud.width * cloud.height == 0U) {
      return;
    }
    const rclcpp::Time stamp(cloud.header.stamp);
    Eigen::Isometry3d sensor_to_map;
    Eigen::Isometry3d robot_to_map;
    if (!lookup(cloud.header.frame_id, stamp, sensor_to_map) ||
      !lookup(robot_frame_, stamp, robot_to_map))
    {
      return;
    }
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.width * cloud.height);
    const Eigen::Isometry3f transform = sensor_to_map.cast<float>();
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      points.push_back(transform * Eigen::Vector3f(*x, *y, *z));
    }
    mapper_->update(
      points, sensor_to_map.translation(), robot_to_map.translation(), stamp.seconds());
    publish(cloud.header.stamp);
  }

  void publish(const builtin_interfaces::msg::Time & stamp)
  {
    const grid_map::GridMap & map = mapper_->map();
    auto msg = grid_map::GridMapRosConverter::toMessage(map);
    msg->header.stamp = stamp;
    map_pub_->publish(std::move(msg));

    // Observed cells as points, for viewers without grid map support; only built when
    // someone listens, as every scan's time adds to the map's delay (ADR 0024).
    if (cloud_pub_->get_subscription_count() > 0) {
      cloud_pub_->publish(layerAsCloud(map, "elevation", stamp));
    }
    if (obstacle_pub_->get_subscription_count() > 0) {
      obstacle_pub_->publish(layerAsCloud(map, "obstacle", stamp));
    }
  }

  // The cells where a layer has a value, as points (x, y, value).
  static sensor_msgs::msg::PointCloud2 layerAsCloud(
    const grid_map::GridMap & map, const std::string & layer,
    const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = map.getFrameId();
    cloud.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    std::vector<Eigen::Vector3d> cells;
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      if (map.isValid(*it, layer)) {
        grid_map::Position3 p;
        map.getPosition3(layer, *it, p);
        cells.push_back(p);
      }
    }
    modifier.resize(cells.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto & c : cells) {
      *x = static_cast<float>(c.x());
      *y = static_cast<float>(c.y());
      *z = static_cast<float>(c.z());
      ++x; ++y; ++z;
    }
    return cloud;
  }

  std::string map_frame_;
  std::string robot_frame_;
  double tf_timeout_{0.2};
  std::unique_ptr<TerrainMapper> mapper_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
};

}  // namespace offroad_terrain

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<offroad_terrain::TerrainMapNode>());
  rclcpp::shutdown();
  return 0;
}
