#include <gtest/gtest.h>

#include "avp_vehicle_interface/gear_logic.hpp"

using namespace avp_vehicle_interface;

TEST(GearLogic, AutowareGearsCollapseToPRND)
{
  EXPECT_EQ(gear_from_autoware(GearCommandMsg::DRIVE), Gear::Drive);
  EXPECT_EQ(gear_from_autoware(GearCommandMsg::DRIVE_5), Gear::Drive);
  EXPECT_EQ(gear_from_autoware(GearCommandMsg::REVERSE), Gear::Reverse);
  EXPECT_EQ(gear_from_autoware(GearCommandMsg::REVERSE_2), Gear::Reverse);
  EXPECT_EQ(gear_from_autoware(GearCommandMsg::PARK), Gear::Park);
  EXPECT_EQ(gear_from_autoware(GearCommandMsg::NEUTRAL), Gear::Neutral);
  EXPECT_FALSE(gear_from_autoware(GearCommandMsg::NONE).has_value());
}

TEST(GearLogic, ReportRoundTrip)
{
  for (auto g : {Gear::Park, Gear::Reverse, Gear::Neutral, Gear::Drive}) {
    EXPECT_EQ(gear_from_autoware(gear_to_autoware(g)), g);
  }
}

TEST(GearLogic, VelocityReportIsNegativeWhenReversing)
{
  EXPECT_DOUBLE_EQ(signed_speed(1.5, Gear::Reverse), -1.5);
  EXPECT_DOUBLE_EQ(signed_speed(1.5, Gear::Drive), 1.5);
}

TEST(GearLogic, ReverseCommandSendsMagnitude)
{
  const auto sc = speed_command(-1.2, Gear::Reverse);
  EXPECT_DOUBLE_EQ(sc.magnitude, 1.2);
  EXPECT_FALSE(sc.direction_conflict);
}

TEST(GearLogic, WrongDirectionForGearHoldsZero)
{
  // Autoware already wants to reverse but the car is still in DRIVE.
  auto sc = speed_command(-1.0, Gear::Drive);
  EXPECT_DOUBLE_EQ(sc.magnitude, 0.0);
  EXPECT_TRUE(sc.direction_conflict);

  sc = speed_command(2.0, Gear::Reverse);
  EXPECT_DOUBLE_EQ(sc.magnitude, 0.0);
  EXPECT_TRUE(sc.direction_conflict);
}

TEST(GearLogic, ParkAndNeutralNeverMove)
{
  EXPECT_DOUBLE_EQ(speed_command(3.0, Gear::Park).magnitude, 0.0);
  EXPECT_DOUBLE_EQ(speed_command(-3.0, Gear::Neutral).magnitude, 0.0);
}
