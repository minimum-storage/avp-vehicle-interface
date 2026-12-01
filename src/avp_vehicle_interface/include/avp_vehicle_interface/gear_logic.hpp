// Pure functions that translate between Autoware's signed-velocity world and the
// car's "magnitude + gear" world. Kept free of ROS node code so they're unit-testable.
//
// Why this matters: Autoware expresses reversing as a NEGATIVE velocity plus
// GearCommand::REVERSE, and its controllers expect VelocityReport to be negative
// while reversing. Most drive-by-wire kits instead take/report a speed MAGNITUDE
// and rely on the gear for direction. Getting this translation wrong (e.g.
// reporting +1 m/s while actually reversing) makes Autoware's longitudinal
// controller fight the car, which is a classic cause of "reversing doesn't work".
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>

#include "avp_can_protocol/protocol.hpp"

namespace avp_vehicle_interface
{

using avp_can_protocol::Gear;
using GearCommandMsg = autoware_vehicle_msgs::msg::GearCommand;
using GearReportMsg = autoware_vehicle_msgs::msg::GearReport;

// Autoware has DRIVE, DRIVE_2..DRIVE_18, REVERSE, REVERSE_2, LOW, ... Our car only
// has P/R/N/D, so collapse them. NONE/unknown -> nullopt (keep the previous gear).
inline std::optional<Gear> gear_from_autoware(uint8_t cmd)
{
  if (cmd == GearCommandMsg::PARK) {return Gear::Park;}
  if (cmd == GearCommandMsg::NEUTRAL) {return Gear::Neutral;}
  if (cmd == GearCommandMsg::REVERSE || cmd == GearCommandMsg::REVERSE_2) {return Gear::Reverse;}
  if (cmd >= GearCommandMsg::DRIVE && cmd < GearCommandMsg::REVERSE) {return Gear::Drive;}
  if (cmd == GearCommandMsg::LOW || cmd == GearCommandMsg::LOW_2) {return Gear::Drive;}
  return std::nullopt;
}

inline uint8_t gear_to_autoware(Gear g)
{
  switch (g) {
    case Gear::Park: return GearReportMsg::PARK;
    case Gear::Reverse: return GearReportMsg::REVERSE;
    case Gear::Neutral: return GearReportMsg::NEUTRAL;
    case Gear::Drive: return GearReportMsg::DRIVE;
  }
  return GearReportMsg::NONE;
}

// Car reports |v|; Autoware wants signed v.
inline double signed_speed(double magnitude, Gear actual_gear)
{
  const double m = std::abs(magnitude);
  return (actual_gear == Gear::Reverse && m > 0.0) ? -m : m;  // avoid reporting -0.0
}

struct SpeedCommand
{
  double magnitude{0.0};
  bool direction_conflict{false};  // Autoware asked to move against the engaged gear
};

// Autoware's signed velocity -> magnitude for the wire. If the sign disagrees with
// the gear the car is actually in (e.g. still in DRIVE while Autoware already wants
// -1 m/s), command zero rather than driving the wrong way.
inline SpeedCommand speed_command(double autoware_velocity, Gear actual_gear)
{
  constexpr double kEps = 1e-3;
  SpeedCommand out;
  switch (actual_gear) {
    case Gear::Drive:
      out.direction_conflict = autoware_velocity < -kEps;
      out.magnitude = out.direction_conflict ? 0.0 : std::max(0.0, autoware_velocity);
      break;
    case Gear::Reverse:
      out.direction_conflict = autoware_velocity > kEps;
      out.magnitude = out.direction_conflict ? 0.0 : std::max(0.0, -autoware_velocity);
      break;
    case Gear::Park:
    case Gear::Neutral:
      out.magnitude = 0.0;
      break;
  }
  return out;
}

}  // namespace avp_vehicle_interface
