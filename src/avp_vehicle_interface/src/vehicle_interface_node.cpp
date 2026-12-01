// Autoware <-> CAN vehicle interface.
//
//   Autoware topics in:   /control/command/control_cmd   (autoware_control_msgs/Control)
//                         /control/command/gear_cmd      (autoware_vehicle_msgs/GearCommand)
//   Autoware topics out:  /vehicle/status/velocity_status (VelocityReport, signed!)
//                         /vehicle/status/steering_status (SteeringReport)
//                         /vehicle/status/gear_status     (GearReport)
//   CAN out: 0x100 CMD_DRIVE at a fixed rate.  CAN in: 0x200 FB_SPEED, 0x201 FB_STEER.
#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>

#include "avp_can_protocol/protocol.hpp"
#include "avp_can_protocol/socketcan.hpp"
#include "avp_vehicle_interface/gear_logic.hpp"

namespace avp_vehicle_interface
{

namespace can = avp_can_protocol;
using autoware_control_msgs::msg::Control;
using autoware_vehicle_msgs::msg::GearCommand;
using autoware_vehicle_msgs::msg::GearReport;
using autoware_vehicle_msgs::msg::SteeringReport;
using autoware_vehicle_msgs::msg::VelocityReport;
using namespace std::chrono_literals;

class VehicleInterfaceNode : public rclcpp::Node
{
public:
  VehicleInterfaceNode()
  : Node("vehicle_interface")
  {
    const auto iface = declare_parameter<std::string>("can_interface", "vcan0");
    max_steer_ = declare_parameter<double>("max_steer_rad", 0.6);
    max_speed_ = declare_parameter<double>("max_speed_mps", 5.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout_s", 0.2);
    fb_timeout_ = declare_parameter<double>("feedback_timeout_s", 0.5);
    const auto rate_hz = declare_parameter<double>("send_rate_hz", 50.0);

    can_ = std::make_unique<can::SocketCan>(
      iface, std::vector<uint32_t>{can::kFbSpeedId, can::kFbSteerId});

    control_sub_ = create_subscription<Control>(
      "/control/command/control_cmd", 1,
      [this](Control::ConstSharedPtr msg) {
        last_control_ = *msg;
        last_control_time_ = now();
      });
    gear_sub_ = create_subscription<GearCommand>(
      "/control/command/gear_cmd", 1,
      [this](GearCommand::ConstSharedPtr msg) {
        if (auto g = gear_from_autoware(msg->command)) {requested_gear_ = *g;}
      });

    velocity_pub_ = create_publisher<VelocityReport>("/vehicle/status/velocity_status", 1);
    steering_pub_ = create_publisher<SteeringReport>("/vehicle/status/steering_status", 1);
    gear_pub_ = create_publisher<GearReport>("/vehicle/status/gear_status", 1);

    send_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() {send_command();});
    rx_timer_ = create_wall_timer(2ms, [this]() {drain_can();});

    RCLCPP_INFO(get_logger(), "Vehicle interface up on %s", iface.c_str());
  }

private:
  void send_command()
  {
    can::DriveCommand cmd;
    cmd.gear = requested_gear_;

    const bool cmd_fresh = last_control_ &&
      (now() - last_control_time_).seconds() < cmd_timeout_;

    if (!cmd_fresh) {
      // Fail-safe: no recent command from Autoware -> stop with firm braking.
      cmd.speed_mps = 0.0;
      cmd.accel_mps2 = 3.0;
      cmd.steer_rad = actual_steer_;  // hold steering where it is
      if (last_control_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "control_cmd timed out (> %.2fs) -- commanding stop", cmd_timeout_);
      }
    } else {
      const auto & c = *last_control_;
      cmd.steer_rad = std::clamp(
        static_cast<double>(c.lateral.steering_tire_angle), -max_steer_, max_steer_);

      // Direction comes from the gear the car is ACTUALLY in, not the one we asked
      // for -- until the shift completes the car must not move.
      const auto sc = speed_command(c.longitudinal.velocity, actual_gear_);
      cmd.speed_mps = std::min(sc.magnitude, max_speed_);
      cmd.accel_mps2 = std::abs(c.longitudinal.acceleration);
      if (sc.direction_conflict) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "velocity %.2f m/s disagrees with engaged gear -- holding at 0 until shift completes",
          c.longitudinal.velocity);
      }
    }

    can_->send(can::kCmdDriveId, can::encode(cmd, tx_counter_++ & 0x0F));

    if (last_feedback_ && (now() - *last_feedback_).seconds() > fb_timeout_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "No vehicle feedback for > %.2fs -- is the vehicle (or mock) running?", fb_timeout_);
    }
  }

  void drain_can()
  {
    while (auto frame = can_->receive()) {
      const auto stamp = now();
      if (frame->id == can::kFbSpeedId) {
        handle_speed(*frame, stamp);
      } else if (frame->id == can::kFbSteerId) {
        handle_steer(*frame, stamp);
      }
    }
  }

  void handle_speed(const can::Frame & f, const rclcpp::Time & stamp)
  {
    const auto fb = can::decode_speed(f.data);
    if (!fb) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Bad FB_SPEED frame dropped");
      return;
    }
    if (!speed_counter_.accept(can::counter_of(f.data))) {
      RCLCPP_DEBUG(get_logger(), "FB_SPEED counter jump (dropped frame?)");
    }
    last_feedback_ = stamp;

    if (fb->flags & can::flags::kGearChangeRejected) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Vehicle rejected gear change (vehicle still moving)");
    }
    if (fb->gear != actual_gear_) {
      RCLCPP_INFO(get_logger(), "Gear engaged: %s -> %s",
        can::to_string(actual_gear_), can::to_string(fb->gear));
    }
    actual_gear_ = fb->gear;

    VelocityReport v;
    v.header.stamp = stamp;
    v.header.frame_id = "base_link";
    v.longitudinal_velocity = static_cast<float>(signed_speed(fb->speed_mps, fb->gear));
    v.lateral_velocity = 0.0f;
    v.heading_rate = 0.0f;  // could be derived from steer + wheelbase
    velocity_pub_->publish(v);

    GearReport g;
    g.stamp = stamp;
    g.report = gear_to_autoware(fb->gear);
    gear_pub_->publish(g);
  }

  void handle_steer(const can::Frame & f, const rclcpp::Time & stamp)
  {
    const auto fb = can::decode_steer(f.data);
    if (!fb) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Bad FB_STEER frame dropped");
      return;
    }
    steer_counter_.accept(can::counter_of(f.data));
    actual_steer_ = fb->steer_rad;

    SteeringReport s;
    s.stamp = stamp;
    s.steering_tire_angle = static_cast<float>(fb->steer_rad);
    steering_pub_->publish(s);
  }

  std::unique_ptr<can::SocketCan> can_;

  double max_steer_, max_speed_, cmd_timeout_, fb_timeout_;

  std::optional<Control> last_control_;
  rclcpp::Time last_control_time_{0, 0, RCL_ROS_TIME};
  std::optional<rclcpp::Time> last_feedback_;
  Gear requested_gear_{Gear::Park};
  Gear actual_gear_{Gear::Park};
  double actual_steer_{0.0};
  uint8_t tx_counter_{0};
  can::CounterChecker speed_counter_, steer_counter_;

  rclcpp::Subscription<Control>::SharedPtr control_sub_;
  rclcpp::Subscription<GearCommand>::SharedPtr gear_sub_;
  rclcpp::Publisher<VelocityReport>::SharedPtr velocity_pub_;
  rclcpp::Publisher<SteeringReport>::SharedPtr steering_pub_;
  rclcpp::Publisher<GearReport>::SharedPtr gear_pub_;
  rclcpp::TimerBase::SharedPtr send_timer_, rx_timer_;
};

}  // namespace avp_vehicle_interface

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<avp_vehicle_interface::VehicleInterfaceNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("vehicle_interface"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
