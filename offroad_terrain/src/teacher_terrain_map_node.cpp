// ROS wrapper around DemTerrainMap: the teacher's terrain map (ADR 0018). Every
// `period_sec` it places the map on the robot's pose from TF, puts every person from
// /team/ground_truth on it, and publishes it on /teacher/terrain/grid_map.
//
// The DEM comes as parameters, which launch/teacher_terrain_map.launch.py reads from
// offroad_worlds: `dem_heights` (the path of heights.npy), `dem_length_x`,
// `dem_length_y` and `dem_cell` (m).
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "grid_map_msgs/msg/grid_map.hpp"
#include "grid_map_ros/GridMapRosConverter.hpp"
#include "offroad_lockstep/participant.hpp"
#include "offroad_msgs/msg/person_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "offroad_terrain/dem_terrain_map.hpp"
#include "offroad_terrain/npy.hpp"

namespace offroad_terrain
{

class TeacherTerrainMapNode : public rclcpp::Node
{
public:
  TeacherTerrainMapNode()
  : Node("teacher_terrain_map_node")
  {
    const auto people_topic = declare_parameter<std::string>(
      "people_topic", "/team/ground_truth");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/teacher/terrain/grid_map");
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
    const double period = declare_parameter<double>("period_sec", 0.1);

    DemGrid dem;
    dem.heights = loadNpy(declare_parameter<std::string>("dem_heights"));
    dem.length_x = declare_parameter<double>("dem_length_x");
    dem.length_y = declare_parameter<double>("dem_length_y");
    dem.cell = declare_parameter<double>("dem_cell");

    DemTerrainMapParams p;
    p.resolution = declare_parameter<double>("resolution", p.resolution);
    p.length_x = declare_parameter<double>("map_length_x", p.length_x);
    p.length_y = declare_parameter<double>("map_length_y", p.length_y);
    p.slope_step.neighbor_cells =
      declare_parameter<int>("neighbor_cells", p.slope_step.neighbor_cells);
    p.slope_step.step_cells = declare_parameter<int>("step_cells", p.slope_step.step_cells);
    p.slope_step.slope_window_cells =
      declare_parameter<int>("slope_window_cells", p.slope_step.slope_window_cells);
    p.person_radius = declare_parameter<double>("person_radius", p.person_radius);
    p.person_height = declare_parameter<double>("person_height", p.person_height);
    const auto dem_rows = static_cast<long>(dem.heights.rows());
    const auto dem_cols = static_cast<long>(dem.heights.cols());
    map_ = std::make_unique<DemTerrainMap>(std::move(dem), p, map_frame_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(output_topic, 10);
    const bool lockstep = offroad_lockstep::enabled(*this);
    rclcpp::SubscriptionOptions inputs;
    if (lockstep) {
      // The people are taken in the tick (inputs_): an executor takes ready messages in
      // no set order, and a tick taken first would use the step before's (2026-12-17).
      inputs_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      inputs.callback_group = inputs_group_;
      inputs_.add_callback_group(inputs_group_, get_node_base_interface());
    }
    people_sub_ = create_subscription<offroad_msgs::msg::PersonArray>(
      people_topic, 10,
      [this](offroad_msgs::msg::PersonArray::ConstSharedPtr msg) {onPeople(*msg);}, inputs);
    // Lockstep (ADR 0024): the coordinator's 'teacher_map' ticks instead of the timer.
    if (lockstep) {
      participant_ =
        std::make_unique<offroad_lockstep::Participant<TeacherTerrainMapNode>>(*this);
      participant_->on("teacher_map", [this]() {
          inputs_.spin_some();
          onTimer();
        });
      participant_->output(map_pub_);
      participant_->start();
    } else {
      timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(period), [this]() {onTimer();});
    }
    RCLCPP_INFO(
      get_logger(), "DEM %ld x %ld, %s -> %s in %s, %.2f m cells, %.1f x %.1f m",
      dem_rows, dem_cols, people_topic.c_str(), output_topic.c_str(), map_frame_.c_str(),
      p.resolution, p.length_x, p.length_y);
  }

private:
  void onPeople(const offroad_msgs::msg::PersonArray & msg)
  {
    if (!msg.header.frame_id.empty() && msg.header.frame_id != map_frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "people in '%s', map in '%s'; ignored",
        msg.header.frame_id.c_str(), map_frame_.c_str());
      return;
    }
    std::vector<Eigen::Vector2d> people;
    people.reserve(msg.people.size());
    for (const auto & person : msg.people) {
      people.emplace_back(person.position.x, person.position.y);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    people_ = std::move(people);
  }

  void onTimer()
  {
    geometry_msgs::msg::TransformStamped robot;
    // Lockstep: the robot at this step, not at the latest transform to arrive, which
    // was now and then the step before's (offroad_lockstep::odomTime).
    tf2::TimePoint when = tf2::TimePointZero;
    if (participant_) {
      const rclcpp::Time step = offroad_lockstep::odomTime(now());
      offroad_lockstep::waitFor(
        [&]() {
          return tf_buffer_->canTransform(map_frame_, robot_frame_, tf2_ros::fromRclcpp(step));
        }, get_logger(), "robot transform of the step");
      when = tf2_ros::fromRclcpp(step);
    }
    try {
      robot = tf_buffer_->lookupTransform(map_frame_, robot_frame_, when);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "TF %s <- %s: %s", map_frame_.c_str(),
        robot_frame_.c_str(), ex.what());
      return;
    }
    std::vector<Eigen::Vector2d> people;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      people = people_;
    }
    map_->update(
      Eigen::Vector2d(robot.transform.translation.x, robot.transform.translation.y), people);
    auto msg = grid_map::GridMapRosConverter::toMessage(map_->map());
    msg->header.stamp = robot.header.stamp;
    map_pub_->publish(std::move(msg));
  }

  std::string map_frame_;
  std::string robot_frame_;
  std::unique_ptr<DemTerrainMap> map_;
  std::mutex mutex_;
  std::vector<Eigen::Vector2d> people_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<offroad_msgs::msg::PersonArray>::SharedPtr people_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<offroad_lockstep::Participant<TeacherTerrainMapNode>> participant_;
  rclcpp::CallbackGroup::SharedPtr inputs_group_;
  rclcpp::executors::SingleThreadedExecutor inputs_;
};

}  // namespace offroad_terrain

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<offroad_terrain::TeacherTerrainMapNode>());
  rclcpp::shutdown();
  return 0;
}
