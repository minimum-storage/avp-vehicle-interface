// Mock drive-by-wire car on the other end of the CAN bus.
//
// Reads 0x100 CMD_DRIVE, simulates actuators + a kinematic bicycle model, and
// sends 0x200 FB_SPEED / 0x201 FB_STEER back -- exactly what a real car's CAN
// gateway would do. Speed feedback is a MAGNITUDE (like real wheel-speed sensors),
// so the interface has to work out direction from the gear.
//
// Realistic behaviours it enforces:
//   * gear interlock: shifting is refused unless the car is (almost) stopped
//   * actuator limits: steering rate limit + lag, acceleration limit
//   * command watchdog: no valid CMD_DRIVE for cmd_timeout_s -> brake to a stop
//   * frame validation: bad checksum / invalid gear frames are ignored
//
// Also publishes /mock_vehicle/odom and TF odom->base_link so you can watch it in RViz.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "avp_can_protocol/protocol.hpp"
#include "avp_can_protocol/socketcan.hpp"

namespace avp_vehicle_interface
{

namespace can = avp_can_protocol;
using can::Gear;
using namespace std::chrono_literals;

class MockVehicleNode : public rclcpp::Node
{
public:
  MockVehicleNode()
  : Node("mock_vehicle")
  {
    const auto iface = declare_parameter<std::string>("can_interface", "vcan0");
    wheelbase_ = declare_parameter<double>("wheelbase_m", 1.69);        // ~Renault Twizy
    steer_rate_ = declare_parameter<double>("max_steer_rate_rad_s", 0.6);
    steer_tau_ = declare_parameter<double>("steer_time_constant_s", 0.15);
    default_accel_ = declare_parameter<double>("default_accel_mps2", 1.0);
    max_accel_ = declare_parameter<double>("max_accel_mps2", 3.0);
    stopped_thresh_ = declare_parameter<double>("stopped_threshold_mps", 0.05);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout_s", 0.3);

    can_ = std::make_unique<can::SocketCan>(iface, std::vector<uint32_t>{can::kCmdDriveId});
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/mock_vehicle/odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    last_step_ = now();
    sim_timer_ = create_wall_timer(10ms, [this]() {step();});          // 100 Hz physics
    fb_timer_ = create_wall_timer(20ms, [this]() {send_feedback();});  // 50 Hz CAN feedback

    RCLCPP_INFO(get_logger(), "Mock vehicle listening on %s", iface.c_str());
  }

private:
  void read_commands()
  {
    while (auto frame = can_->receive()) {
      const auto cmd = can::decode_drive(frame->data);
      if (!cmd) {
        flags_ |= can::flags::kBadFrame;
        continue;
      }
      if (!counter_.accept(can::counter_of(frame->data))) {
        RCLCPP_DEBUG(get_logger(), "CMD_DRIVE counter jump");
      }
      cmd_ = *cmd;
      last_cmd_time_ = now();
    }
  }

  void step()
  {
    read_commands();

    const auto t = now();
    const double dt = std::clamp((t - last_step_).seconds(), 0.0, 0.05);
    last_step_ = t;

    const bool cmd_fresh = last_cmd_time_ && (t - *last_cmd_time_).seconds() < cmd_timeout_;
    if (cmd_fresh) {
      flags_ &= ~can::flags::kCommandTimeout;
    } else {
      flags_ |= can::flags::kCommandTimeout;
    }

    // --- gear interlock ---
    if (cmd_fresh && cmd_.gear != gear_) {
      if (speed_ < stopped_thresh_) {
        RCLCPP_INFO(get_logger(), "Shifted %s -> %s",
          can::to_string(gear_), can::to_string(cmd_.gear));
        gear_ = cmd_.gear;
        flags_ &= ~can::flags::kGearChangeRejected;
      } else {
        flags_ |= can::flags::kGearChangeRejected;
      }
    } else if (cmd_.gear == gear_) {
      flags_ &= ~can::flags::kGearChangeRejected;
    }

    // --- longitudinal: approach target speed magnitude under an accel limit ---
    double target = cmd_fresh ? cmd_.speed_mps : 0.0;
    if (gear_ == Gear::Park || gear_ == Gear::Neutral) {target = 0.0;}
    double accel = cmd_fresh && cmd_.accel_mps2 > 0.0 ? cmd_.accel_mps2 : default_accel_;
    if (!cmd_fresh) {accel = max_accel_;}  // emergency-ish stop
    accel = std::min(accel, max_accel_);
    const double dv = std::clamp(target - speed_, -accel * dt, accel * dt);
    speed_ = std::max(0.0, speed_ + dv);

    // --- lateral: first-order lag + rate limit ---
    const double steer_target = cmd_fresh ? cmd_.steer_rad : steer_;
    const double desired_rate = (steer_target - steer_) / std::max(steer_tau_, 1e-3);
    steer_ += std::clamp(desired_rate, -steer_rate_, steer_rate_) * dt;

    // --- kinematic bicycle model (rear axle reference) ---
    const double v = gear_ == Gear::Reverse ? -speed_ : speed_;
    x_ += v * std::cos(yaw_) * dt;
    y_ += v * std::sin(yaw_) * dt;
    const double yaw_rate = v / wheelbase_ * std::tan(steer_);
    yaw_ += yaw_rate * dt;

    publish_pose(t, v, yaw_rate);
  }

  void send_feedback()
  {
    const uint8_t c = fb_counter_++ & 0x0F;
    can_->send(can::kFbSpeedId, can::encode(can::SpeedFeedback{speed_, gear_, flags_}, c));
    can_->send(can::kFbSteerId, can::encode(can::SteerFeedback{steer_}, c));
    flags_ &= ~can::flags::kBadFrame;  // report once, then clear
  }

  void publish_pose(const rclcpp::Time & t, double v, double yaw_rate)
  {
    const double qz = std::sin(yaw_ / 2.0), qw = std::cos(yaw_ / 2.0);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = t;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation.z = qz;
    tf.transform.rotation.w = qw;
    tf_->sendTransform(tf);

    nav_msgs::msg::Odometry odom;
    odom.header = tf.header;
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    odom.twist.twist.linear.x = v;
    odom.twist.twist.angular.z = yaw_rate;
    odom_pub_->publish(odom);
  }

  std::unique_ptr<can::SocketCan> can_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr sim_timer_, fb_timer_;

  double wheelbase_, steer_rate_, steer_tau_, default_accel_, max_accel_;
  double stopped_thresh_, cmd_timeout_;

  can::DriveCommand cmd_;
  std::optional<rclcpp::Time> last_cmd_time_;
  can::CounterChecker counter_;
  rclcpp::Time last_step_;

  Gear gear_{Gear::Park};
  double speed_{0.0};  // magnitude
  double steer_{0.0};
  double x_{0.0}, y_{0.0}, yaw_{0.0};
  uint8_t flags_{0};
  uint8_t fb_counter_{0};
};

}  // namespace avp_vehicle_interface

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<avp_vehicle_interface::MockVehicleNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mock_vehicle"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
