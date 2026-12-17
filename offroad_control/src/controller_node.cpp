// A Nav2 controller plugin called on simulated time (ADR 0018, implementation note of
// 2026-12-10).
//
// Nav2's controller_server runs its control loop on a wall-clock rate
// (rclcpp::WallRate), and episodes run the simulation as fast as it goes, about 17 times
// faster than real time: at 20 Hz it would update the command about every 0.85 s of
// simulated time. This node does what controller_server does for one controller, but on
// a timer of simulated time: it owns a costmap (Costmap2DROS, parameters under
// local_costmap), loads the controller and a goal checker with pluginlib, and every
// `period` s of simulated time hands the controller the latest path and speed limit and
// publishes its command: every 1 / controller_frequency s. The controller's parameters
// are under the plugin name FollowPath, as in controller_server. A node that fails to
// configure or activate exits with an error rather than leave the robot without commands.
//
// No path, a path of fewer than two poses, or a speed limit of zero publish a zero
// command without calling the controller: the rule program stands the robot still so.
// A controller that throws (no valid command) gives a zero command too, and is counted.
// Ticks that come late, more than 1.5 periods of simulated time after the one before,
// are counted as well: the timer can only keep its rate when the computation keeps up
// with the simulation. The counts are logged when the node ends.
//
// Every command, zero ones included, changes from the one before by at most
// max_linear_accel (m/s^2) and max_angular_accel (rad/s^2) times the simulated time since
// it, and the linear acceleration itself by at most max_linear_jerk (m/s^3): a stop, a
// start or a new speed limit becomes an S-curve instead of a step, which the robot felt
// as jerk (2.c; acceleration_limit.hpp). Zero or less turns a limit off. The safety filter
// after this node still stops the robot at once when it must.
//
// In lockstep (ADR 0024) the coordinator's 'control' ticks replace the timer, and the
// costmap is updated in the tick instead of in Nav2's own loop, which counts real time
// (update_frequency 0 turns that loop off): first the costmap's waiting messages are
// taken (its node is spun here, not in a thread of its own), so it has the terrain map
// of this step, then updateMap(), then the command. The odometry and the robot's
// transform come from Gazebo, not from a stage before this one, so nothing makes them
// arrive before the tick: the tick waits for those of its step, or the command was made
// now and then from the step before's speed (2026-12-17).

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/node_thread.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "offroad_control/acceleration_limit.hpp"
#include "offroad_costmap/activate.hpp"
#include "offroad_lockstep/participant.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer_interface.h"

namespace offroad_control
{

using CallbackReturn = nav2_util::CallbackReturn;

class ControllerNode : public nav2_util::LifecycleNode
{
public:
  explicit ControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : nav2_util::LifecycleNode("sim_time_controller", "", options),
    controller_loader_(new pluginlib::ClassLoader<nav2_core::Controller>(
        "nav2_core", "nav2_core::Controller")),
    goal_checker_loader_(new pluginlib::ClassLoader<nav2_core::GoalChecker>(
        "nav2_core", "nav2_core::GoalChecker"))
  {
    declare_parameter("controller_plugin",
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
    declare_parameter("goal_checker_plugin", "nav2_controller::SimpleGoalChecker");
    // Nav2's own name: the plugins read it too (MPPI checks it against its model_dt).
    declare_parameter("controller_frequency", 20.0);
    declare_parameter("cmd_vel_topic", "/cmd_vel_raw");
    declare_parameter("odom_topic", "/odom");
    declare_parameter("plan_topic", "plan");
    declare_parameter("speed_limit_topic", "speed_limit");
    declare_parameter("max_linear_accel", 1.0);
    declare_parameter("max_angular_accel", 3.0);
    declare_parameter("max_linear_jerk", 2.0);
    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
      "local_costmap", std::string{get_namespace()}, "local_costmap",
      get_parameter("use_sim_time").as_bool());
    lockstep_ = offroad_lockstep::enabled(*this);
  }

  ~ControllerNode() override
  {
    RCLCPP_INFO(get_logger(), "%d ticks, %d late, %d controller failures", ticks_,
      late_ticks_, failures_);
    // The plugins first, while their libraries are loaded, then the costmap and its
    // thread: left to the members' order, MPPI crashed the process on the way out.
    participant_.reset();
    timer_.reset();
    controller_.reset();
    goal_checker_.reset();
    costmap_thread_.reset();
    costmap_executor_.reset();
    costmap_ros_.reset();
    // Never unload the plugins' libraries: unloading them as the process ended crashed
    // it (exit code -11) with RPP and MPPI alike, after everything was saved. The
    // operating system frees them.
    controller_loader_.release();
    goal_checker_loader_.release();
  }

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    costmap_ros_->configure();
    if (lockstep_) {
      costmap_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
      costmap_executor_->add_node(costmap_ros_->get_node_base_interface());
    } else {
      costmap_thread_ = std::make_unique<nav2_util::NodeThread>(costmap_ros_);
    }
    auto node = shared_from_this();
    controller_ = controller_loader_->createSharedInstance(
      get_parameter("controller_plugin").as_string());
    controller_->configure(node, "FollowPath", costmap_ros_->getTfBuffer(), costmap_ros_);
    goal_checker_ = goal_checker_loader_->createSharedInstance(
      get_parameter("goal_checker_plugin").as_string());
    goal_checker_->initialize(node, "goal_checker", costmap_ros_);

    period_ = 1.0 / get_parameter("controller_frequency").as_double();
    max_linear_accel_ = get_parameter("max_linear_accel").as_double();
    max_angular_accel_ = get_parameter("max_angular_accel").as_double();
    max_linear_jerk_ = get_parameter("max_linear_jerk").as_double();
    cmd_publisher_ = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("cmd_vel_topic").as_string(), 10);
    rclcpp::SubscriptionOptions inputs;
    if (lockstep_) {
      // Taken in the tick, by the costmap's executor (waitForInputs): an executor takes
      // ready messages in no set order, and a tick taken before the step's plan, which
      // had arrived, ran on the step before's (2026-12-17).
      inputs_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      inputs.callback_group = inputs_group_;
      costmap_executor_->add_callback_group(inputs_group_, get_node_base_interface());
    }
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("odom_topic").as_string(), 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        velocity_ = msg->twist.twist;
        odom_stamp_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
      }, inputs);
    plan_subscription_ = create_subscription<nav_msgs::msg::Path>(
      get_parameter("plan_topic").as_string(), 1,
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {plan_ = *msg; new_plan_ = true;}, inputs);
    limit_subscription_ = create_subscription<nav2_msgs::msg::SpeedLimit>(
      get_parameter("speed_limit_topic").as_string(), 1,
      [this](nav2_msgs::msg::SpeedLimit::ConstSharedPtr msg) {speed_limit_ = msg->speed_limit;},
      inputs);
    RCLCPP_INFO(get_logger(), "%s every %.3f s of simulated time",
      get_parameter("controller_plugin").as_string().c_str(), period_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    if (lockstep_) {
      offroad_costmap::activateWithoutLoop(*costmap_ros_);
    } else {
      costmap_ros_->activate();
    }
    controller_->activate();
    cmd_publisher_->on_activate();
    if (lockstep_) {
      participant_ = std::make_unique<offroad_lockstep::Participant<ControllerNode>>(*this);
      participant_->on("control", [this]() {
          waitForInputs();
          costmap_executor_->spin_some();
          costmap_ros_->updateMap();
          tick();
        });
      participant_->output(cmd_publisher_);
      participant_->start();
    } else {
      timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(period_), [this]() {tick();});
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    timer_.reset();
    controller_->deactivate();
    costmap_ros_->deactivate();
    cmd_publisher_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    controller_->cleanup();
    costmap_ros_->cleanup();
    costmap_thread_.reset();
    return CallbackReturn::SUCCESS;
  }

private:
  // Lockstep: takes the plan and the speed limit of this step, which have arrived, and
  // waits until the odometry of this step (the latest at or before now) and the robot's
  // transform at its time are here.
  void waitForInputs()
  {
    const rclcpp::Time when = offroad_lockstep::odomTime(get_clock()->now());
    offroad_lockstep::waitFor(
      [this, &when]() {
        costmap_executor_->spin_some();
        return odom_stamp_ >= when && costmap_ros_->getTfBuffer()->canTransform(
          costmap_ros_->getGlobalFrameID(), costmap_ros_->getBaseFrameID(),
          tf2_ros::fromRclcpp(when));
      }, get_logger(), "odometry or transform of the step");
  }

  void tick()
  {
    const rclcpp::Time now = get_clock()->now();
    const double dt = last_tick_.nanoseconds() > 0 ? (now - last_tick_).seconds() : period_;
    if (last_tick_.nanoseconds() > 0 && dt > 1.5 * period_) {
      ++late_ticks_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "%d late ticks so far, the last %.3f s after the one before", late_ticks_,
        (now - last_tick_).seconds());
    }
    last_tick_ = now;
    ++ticks_;

    geometry_msgs::msg::Twist command;
    geometry_msgs::msg::PoseStamped pose;
    if (plan_.poses.size() >= 2 && speed_limit_ > 1e-3 && costmap_ros_->getRobotPose(pose)) {
      if (new_plan_) {
        controller_->setPlan(plan_);
        new_plan_ = false;
      }
      controller_->setSpeedLimit(speed_limit_, false);
      try {
        command = controller_->computeVelocityCommands(pose, velocity_, goal_checker_.get()).twist;
      } catch (const std::exception & e) {
        ++failures_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "controller failed (%d times so far): %s", failures_, e.what());
        command = geometry_msgs::msg::Twist();
      }
    }
    linear_ = limitRamp(linear_, command.linear.x, max_linear_accel_, max_linear_jerk_, dt);
    command.linear.x = linear_.value;
    command.angular.z = angular_ =
      limitChange(angular_, command.angular.z, max_angular_accel_, dt);
    cmd_publisher_->publish(command);
  }

  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> controller_loader_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::GoalChecker>> goal_checker_loader_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_util::NodeThread> costmap_thread_;
  std::shared_ptr<nav2_core::Controller> controller_;
  std::shared_ptr<nav2_core::GoalChecker> goal_checker_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  rclcpp::Subscription<nav2_msgs::msg::SpeedLimit>::SharedPtr limit_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool lockstep_{false};
  rclcpp::executors::SingleThreadedExecutor::SharedPtr costmap_executor_;
  rclcpp::CallbackGroup::SharedPtr inputs_group_;  // lockstep: odometry, plan, limit
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<offroad_lockstep::Participant<ControllerNode>> participant_;

  double period_{0.05};
  double max_linear_accel_{1.0};
  double max_angular_accel_{3.0};
  double max_linear_jerk_{2.0};
  Ramp linear_;  // the last linear command and its acceleration
  double angular_{0.0};  // the last angular command
  nav_msgs::msg::Path plan_;
  bool new_plan_{false};
  double speed_limit_{0.0};
  geometry_msgs::msg::Twist velocity_;
  rclcpp::Time last_tick_{0, 0, RCL_ROS_TIME};
  int ticks_{0};
  int late_ticks_{0};
  int failures_{0};
};

}  // namespace offroad_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<offroad_control::ControllerNode>();
  using lifecycle_msgs::msg::State;
  if (node->configure().id() != State::PRIMARY_STATE_INACTIVE ||
    node->activate().id() != State::PRIMARY_STATE_ACTIVE)
  {
    RCLCPP_FATAL(node->get_logger(), "could not configure and activate the controller");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
