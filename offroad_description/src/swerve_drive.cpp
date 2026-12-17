// SwerveDrive: the stand-in's four-wheel steering in Gazebo (ADR 0020), in place of
// DiffDrive. It takes the same command (gz.msgs.Twist on <topic>: x speed, z turn rate),
// limits it as DiffDrive did (ADR 0015), and every step turns each wheel's steering
// joint toward the direction its corner moves and spins the wheel at that speed
// (swerve_kinematics.hpp).
//
// It counts the commands it has received on /lockstep/drive_ack (gz.msgs.Int32), so the
// lockstep coordinator (ADR 0024) steps only once the step's command is here.
//
// <plugin filename="offroad_swerve_drive" name="offroad_description::SwerveDrive">
//   <topic>/cmd_vel</topic>
//   <wheel_radius>0.1</wheel_radius>
//   <corner steer="steer_front_left_joint" wheel="drive_wheel_front_left_joint"
//           x="0.22" y="0.22"/>          (one per wheel)
//   <steer_gain>10</steer_gain>          1/s
//   <max_steer_rate>6</max_steer_rate>   rad/s
//   <max_linear_velocity>1.0</max_linear_velocity>, <min_linear_velocity>,
//   <max_angular_velocity>, <max_linear_acceleration>, <max_linear_deceleration>
// </plugin>

#include <gz/msgs/int32.pb.h>
#include <gz/msgs/twist.pb.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/transport/Node.hh>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "offroad_description/swerve_kinematics.hpp"

namespace offroad_description
{

class SwerveDrive
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    auto get = [&sdf](const std::string & name, double fallback) {
        return sdf->Get<double>(name, fallback).first;
      };
    wheel_radius_ = get("wheel_radius", 0.1);
    steer_gain_ = get("steer_gain", 10.0);
    max_steer_rate_ = get("max_steer_rate", 6.0);
    max_v_ = get("max_linear_velocity", 1.0);
    min_v_ = get("min_linear_velocity", -0.5);
    max_w_ = get("max_angular_velocity", 1.5);
    max_accel_ = get("max_linear_acceleration", 1.0);
    max_decel_ = get("max_linear_deceleration", 1.0);

    for (auto e = sdf->FindElement("corner"); e; e = e->GetNextElement("corner")) {
      Corner c;
      c.steer_name = e->Get<std::string>("steer");
      c.wheel_name = e->Get<std::string>("wheel");
      c.x = e->Get<double>("x");
      c.y = e->Get<double>("y");
      corners_.push_back(c);
    }
    for (auto & c : corners_) {
      c.steer = model_.JointByName(ecm, c.steer_name);
      c.wheel = model_.JointByName(ecm, c.wheel_name);
      if (c.steer == gz::sim::kNullEntity || c.wheel == gz::sim::kNullEntity) {
        gzerr << "SwerveDrive: no joint " << c.steer_name << " or " << c.wheel_name
              << "\n";
        corners_.clear();
        return;
      }
    }
    const auto topic = sdf->Get<std::string>("topic", "/cmd_vel").first;
    ack_ = node_.Advertise<gz::msgs::Int32>("/lockstep/drive_ack");
    node_.Subscribe(topic, &SwerveDrive::OnCommand, this);
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm)
  override
  {
    if (info.paused || corners_.empty()) {
      return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    double target_v;
    double target_w;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      target_v = target_v_;
      target_w = target_w_;
    }
    v_ = limitCommand(v_, target_v, min_v_, max_v_, max_accel_, max_decel_, dt);
    w_ = limitCommand(w_, target_w, -max_w_, max_w_, 0.0, 0.0, dt);

    for (auto & c : corners_) {
      const double position = SteerPosition(ecm, c.steer);
      const auto command = wheelCommand(v_, w_, c.x, c.y, c.angle);
      c.angle = command.angle;
      SetVelocity(ecm, c.steer, steerRate(position, command.angle, steer_gain_,
        max_steer_rate_));
      SetVelocity(ecm, c.wheel,
        alignedSpeed(command.speed, command.angle - position) / wheel_radius_);
    }
  }

private:
  struct Corner
  {
    std::string steer_name;
    std::string wheel_name;
    double x{0.0};
    double y{0.0};
    gz::sim::Entity steer{gz::sim::kNullEntity};
    gz::sim::Entity wheel{gz::sim::kNullEntity};
    double angle{0.0};  // the last steering target
  };

  void OnCommand(const gz::msgs::Twist & msg)
  {
    gz::msgs::Int32 ack;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      target_v_ = msg.linear().x();
      target_w_ = msg.angular().z();
      ack.set_data(++commands_);
    }
    ack_.Publish(ack);
  }

  static double SteerPosition(gz::sim::EntityComponentManager & ecm, gz::sim::Entity joint)
  {
    auto position = ecm.Component<gz::sim::components::JointPosition>(joint);
    if (!position) {
      ecm.CreateComponent(joint, gz::sim::components::JointPosition());
      return 0.0;
    }
    return position->Data().empty() ? 0.0 : position->Data()[0];
  }

  static void SetVelocity(
    gz::sim::EntityComponentManager & ecm, gz::sim::Entity joint, double velocity)
  {
    auto cmd = ecm.Component<gz::sim::components::JointVelocityCmd>(joint);
    if (cmd) {
      *cmd = gz::sim::components::JointVelocityCmd({velocity});
    } else {
      ecm.CreateComponent(joint, gz::sim::components::JointVelocityCmd({velocity}));
    }
  }

  gz::sim::Model model_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher ack_;
  int commands_{0};
  std::vector<Corner> corners_;
  std::mutex mutex_;
  double target_v_{0.0};
  double target_w_{0.0};
  double v_{0.0};
  double w_{0.0};
  double wheel_radius_{0.1};
  double steer_gain_{10.0};
  double max_steer_rate_{6.0};
  double max_v_{1.0};
  double min_v_{-0.5};
  double max_w_{1.5};
  double max_accel_{1.0};
  double max_decel_{1.0};
};

}  // namespace offroad_description

GZ_ADD_PLUGIN(
  offroad_description::SwerveDrive, gz::sim::System,
  offroad_description::SwerveDrive::ISystemConfigure,
  offroad_description::SwerveDrive::ISystemPreUpdate)
