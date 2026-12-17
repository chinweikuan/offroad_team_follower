// The C++ participant with ROS: ticks, the clock, reports (ADR 0024).

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "offroad_lockstep/participant.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/header.hpp"

using std_msgs::msg::Header;

namespace
{

builtin_interfaces::msg::Time stamp(int sec, int nanosec)
{
  builtin_interfaces::msg::Time t;
  t.sec = sec;
  t.nanosec = nanosec;
  return t;
}

class ParticipantTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("use_sim_time", true), rclcpp::Parameter("lockstep", true)});
    worker_ = std::make_shared<rclcpp::Node>("worker", options);
    ASSERT_TRUE(offroad_lockstep::enabled(*worker_));
    participant_ = std::make_unique<offroad_lockstep::Participant<rclcpp::Node>>(*worker_);
    participant_->on("control", [this]() {calls_.push_back(worker_->now().seconds());});
    participant_->start();

    harness_ = std::make_shared<rclcpp::Node>("harness");
    clock_ = harness_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    tick_ = harness_->create_publisher<Header>(offroad_lockstep::kTick, offroad_lockstep::qos());
    done_sub_ = harness_->create_subscription<Header>(
      offroad_lockstep::kDone, offroad_lockstep::qos(),
      [this](Header::ConstSharedPtr msg) {done_.push_back(*msg);});
    ready_sub_ = harness_->create_subscription<Header>(
      offroad_lockstep::kReady, offroad_lockstep::qos(),
      [this](Header::ConstSharedPtr msg) {ready_.push_back(*msg);});
    executor_.add_node(worker_);
    executor_.add_node(harness_);
  }

  template<typename Until>
  bool spin(Until until, std::chrono::milliseconds limit = std::chrono::seconds(5))
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!until() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(20));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return until();
  }

  void setClock(int sec, int nanosec)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock = stamp(sec, nanosec);
    clock_->publish(msg);
  }

  std::shared_ptr<rclcpp::Node> worker_;
  std::shared_ptr<rclcpp::Node> harness_;
  std::unique_ptr<offroad_lockstep::Participant<rclcpp::Node>> participant_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<Header>::SharedPtr tick_;
  rclcpp::Subscription<Header>::SharedPtr done_sub_;
  rclcpp::Subscription<Header>::SharedPtr ready_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<double> calls_;
  std::vector<Header> done_;
  std::vector<Header> ready_;
};

TEST_F(ParticipantTest, AnnouncesItselfUntilTheFirstTick)
{
  ASSERT_TRUE(spin([this]() {return !ready_.empty();}));
  EXPECT_EQ(ready_.front().frame_id, "/worker");
}

TEST_F(ParticipantTest, RunsTheStageOnceTheClockHasTheTickAndReports)
{
  ASSERT_TRUE(spin([this]() {return !ready_.empty();}));
  setClock(1, 0);
  ASSERT_TRUE(spin([this]() {return worker_->now().nanoseconds() == 1'000'000'000;}));
  Header tick;
  tick.stamp = stamp(1, 50'000'000);
  tick.frame_id = "control";
  // The clock reaches the tick's time a moment after the tick (its own thread).
  std::thread later([this]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      setClock(1, 50'000'000);
    });
  tick_->publish(tick);
  ASSERT_TRUE(spin([this]() {return !done_.empty();}));
  later.join();
  ASSERT_EQ(calls_.size(), 1U);
  EXPECT_DOUBLE_EQ(calls_.front(), 1.05);
  EXPECT_EQ(done_.front().frame_id, "/worker");
  EXPECT_EQ(done_.front().stamp.nanosec, 50'000'000U);
}

TEST_F(ParticipantTest, IgnoresOtherStages)
{
  setClock(2, 0);
  ASSERT_TRUE(spin([this]() {return worker_->now().nanoseconds() > 0;}));
  Header tick;
  tick.stamp = stamp(2, 0);
  tick.frame_id = "decide";
  tick_->publish(tick);
  spin([]() {return false;}, std::chrono::milliseconds(300));
  EXPECT_TRUE(calls_.empty());
  EXPECT_TRUE(done_.empty());
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
