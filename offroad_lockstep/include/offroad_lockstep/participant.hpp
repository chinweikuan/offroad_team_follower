// A node's side of lockstep (ADR 0024), for C++ nodes: as offroad_lockstep/participant.py.
//
// The coordinator ticks a stage (std_msgs/Header: the stage's name and the step's time);
// the participant runs the node's callback for it, waits until every subscriber has the
// node's messages (wait_for_all_acked), and reports done (the node's name and the time).
// rclcpp keeps the node's clock in a thread of its own (NodeOptions::use_clock_thread),
// so a tick ahead of the clock waits for it here. The tick subscription is made in
// start(), after the node's other subscriptions. Until the first tick the participant
// announces itself every 0.5 s of real time once ready.

#ifndef OFFROAD_LOCKSTEP__PARTICIPANT_HPP_
#define OFFROAD_LOCKSTEP__PARTICIPANT_HPP_

#include <chrono>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace offroad_lockstep
{

inline constexpr const char * kTick = "/lockstep/tick";
inline constexpr const char * kDone = "/lockstep/done";
inline constexpr const char * kReady = "/lockstep/ready";

inline rclcpp::QoS qos() {return rclcpp::QoS(100).reliable();}

// Gazebo's odometry and the robot's transform, 50 Hz. They come from Gazebo, not from a
// stage, so nothing makes them arrive before a tick: a node reading them in a stage
// waits for those of its step, the latest at or before its time (2026-12-17).
inline constexpr int64_t kOdomPeriodNs = 20000000;

inline rclcpp::Time odomTime(const rclcpp::Time & t)
{
  return rclcpp::Time((t.nanoseconds() / kOdomPeriodNs) * kOdomPeriodNs, t.get_clock_type());
}

// Polls `ready` until it holds, or warns after 5 s of real time and gives up.
inline void waitFor(
  const std::function<bool()> & ready, const rclcpp::Logger & logger, const std::string & what)
{
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!ready()) {
    if (std::chrono::steady_clock::now() > give_up) {
      RCLCPP_WARN(logger, "lockstep: no %s", what.c_str());
      return;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
}

// The node's lockstep parameter, declared here if the node has not; its default is the
// environment variable OFFROAD_LOCKSTEP, as in participant.py.
inline bool fromEnvironment()
{
  const char * value = std::getenv("OFFROAD_LOCKSTEP");
  return value != nullptr && (std::string(value) == "1" || std::string(value) == "true");
}

template<typename NodeT>
bool enabled(NodeT & node)
{
  if (!node.has_parameter("lockstep")) {
    node.declare_parameter("lockstep", fromEnvironment());
  }
  return node.get_parameter("lockstep").as_bool();
}

template<typename NodeT>
class Participant
{
public:
  explicit Participant(NodeT & node, bool ready = true)
  : node_(node), name_(node.get_fully_qualified_name()), ready_(ready)
  {
    done_pub_ = rclcpp::create_publisher<std_msgs::msg::Header>(node_, kDone, qos());
    ready_pub_ = rclcpp::create_publisher<std_msgs::msg::Header>(node_, kReady, qos());
  }

  void on(const std::string & stage, std::function<void()> callback)
  {
    callbacks_[stage] = std::move(callback);
  }

  void output(std::shared_ptr<rclcpp::PublisherBase> publisher)
  {
    outputs_.push_back(std::move(publisher));
  }

  void set_ready() {ready_ = true;}

  // Subscribes to the ticks: after the node's other subscriptions.
  void start()
  {
    tick_sub_ = rclcpp::create_subscription<std_msgs::msg::Header>(
      node_, kTick, qos(),
      [this](std_msgs::msg::Header::ConstSharedPtr msg) {onTick(*msg);});
    announce_ = node_.create_wall_timer(
      std::chrono::milliseconds(500), [this]() {
        if (ready_ && !ticked_) {
          std_msgs::msg::Header msg;
          msg.frame_id = name_;
          ready_pub_->publish(msg);
        }
      });
  }

  // Done at `stamp`: for nodes that work on a message, not on a tick.
  void report(const builtin_interfaces::msg::Time & stamp)
  {
    for (const auto & publisher : outputs_) {
      if (!publisher->wait_for_all_acked(std::chrono::seconds(10))) {
        RCLCPP_WARN(node_.get_logger(), "%s: not acknowledged", publisher->get_topic_name());
      }
    }
    std_msgs::msg::Header msg;
    msg.stamp = stamp;
    msg.frame_id = name_;
    done_pub_->publish(msg);
  }

private:
  void onTick(const std_msgs::msg::Header & msg)
  {
    const auto callback = callbacks_.find(msg.frame_id);
    if (callback == callbacks_.end()) {
      return;
    }
    ticked_ = true;
    const rclcpp::Time stamp(msg.stamp, RCL_ROS_TIME);
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (node_.get_clock()->now() < stamp) {
      if (std::chrono::steady_clock::now() > give_up) {
        RCLCPP_ERROR(node_.get_logger(), "the clock did not reach the tick at %.3f s",
          stamp.seconds());
        return;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    callback->second();
    report(msg.stamp);
  }

  NodeT & node_;
  std::string name_;
  bool ready_;
  bool ticked_{false};
  std::map<std::string, std::function<void()>> callbacks_;
  std::vector<std::shared_ptr<rclcpp::PublisherBase>> outputs_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr done_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr ready_pub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr tick_sub_;
  rclcpp::TimerBase::SharedPtr announce_;
};

}  // namespace offroad_lockstep

#endif  // OFFROAD_LOCKSTEP__PARTICIPANT_HPP_
