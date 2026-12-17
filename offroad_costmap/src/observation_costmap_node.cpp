// The observation's costmap in lockstep (ADR 0024).
//
// Nav2's costmap with the terrain layer, configured as the nav2_costmap_2d node runs it
// for the observation (offroad_observation/config/observation.yaml), but updated and
// published on the coordinator's 'obs_costmap' ticks: Nav2's own update loop counts
// real time (rclcpp::WallRate), so update_frequency is set to 0, which turns it off. The
// tick updates the map and publishes it on costmap_raw, as Nav2 would, stamped with the
// step's time. Activating waits for the robot's transform, so the coordinator lists this
// node among those ready only after its first step. The ticks come to
// /observation_costmap/observation_costmap_tick.

#include <cstdlib>
#include <memory>
#include <mutex>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "offroad_costmap/activate.hpp"
#include "offroad_lockstep/participant.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer_interface.h"

namespace
{

nav2_msgs::msg::Costmap toMessage(nav2_costmap_2d::Costmap2DROS & costmap_ros)
{
  nav2_msgs::msg::Costmap msg;
  msg.header.frame_id = costmap_ros.getGlobalFrameID();
  msg.header.stamp = costmap_ros.now();
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros.getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
  msg.metadata.map_load_time = msg.header.stamp;
  msg.metadata.update_time = msg.header.stamp;
  msg.metadata.layer = "master";
  msg.metadata.resolution = static_cast<float>(costmap->getResolution());
  msg.metadata.size_x = costmap->getSizeInCellsX();
  msg.metadata.size_y = costmap->getSizeInCellsY();
  msg.metadata.origin.position.x = costmap->getOriginX();
  msg.metadata.origin.position.y = costmap->getOriginY();
  msg.metadata.origin.orientation.w = 1.0;
  const unsigned char * data = costmap->getCharMap();
  msg.data.assign(data, data + msg.metadata.size_x * msg.metadata.size_y);
  return msg;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    "observation_costmap", "/", "observation_costmap", true);
  costmap->set_parameter(rclcpp::Parameter("update_frequency", 0.0));
  costmap->configure();
  offroad_costmap::activateWithoutLoop(*costmap);
  auto publisher = rclcpp::create_publisher<nav2_msgs::msg::Costmap>(
    *costmap, "costmap_raw", rclcpp::QoS(1).transient_local().reliable());

  // The ticks come to a node of their own; the costmap's node, with the terrain layer's
  // subscription, is spun in the tick: an executor takes ready messages in no set order,
  // and a tick taken before the step's terrain map, which had arrived, would have
  // updated the costmap from the step before's (2026-12-17).
  rclcpp::executors::SingleThreadedExecutor costmap_executor;
  costmap_executor.add_node(costmap->get_node_base_interface());
  auto ticks = std::make_shared<rclcpp::Node>(
    "observation_costmap_tick", "/observation_costmap",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  offroad_lockstep::Participant<rclcpp::Node> participant(*ticks);
  participant.on("obs_costmap", [&]() {
      costmap_executor.spin_some();
      // The rolling window follows the robot at this step, not at the latest transform
      // to arrive (offroad_lockstep::odomTime).
      const rclcpp::Time when = offroad_lockstep::odomTime(costmap->now());
      offroad_lockstep::waitFor(
        [&]() {
          return costmap->getTfBuffer()->canTransform(
            costmap->getGlobalFrameID(), costmap->getBaseFrameID(), tf2_ros::fromRclcpp(when));
        }, costmap->get_logger(), "robot transform of the step");
      costmap->updateMap();
      publisher->publish(toMessage(*costmap));
    });
  participant.output(publisher);
  participant.start();
  rclcpp::spin(ticks);
  rclcpp::shutdown();
  // Leave without the destructors: destroying the costmap unloads its plugins' library
  // while the layers still exist, and the process aborted (exit code -6) after every
  // episode, as offroad_control's controller node did before it stopped unloading them.
  std::quick_exit(0);
}
