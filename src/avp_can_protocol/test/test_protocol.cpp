#include <gtest/gtest.h>

#include "avp_can_protocol/protocol.hpp"

using namespace avp_can_protocol;

TEST(Protocol, DriveCommandRoundTrip)
{
  DriveCommand in;
  in.steer_rad = -0.345;
  in.speed_mps = 2.37;
  in.accel_mps2 = 1.5;
  in.gear = Gear::Reverse;

  const auto out = decode_drive(encode(in, 5));
  ASSERT_TRUE(out.has_value());
  EXPECT_NEAR(out->steer_rad, in.steer_rad, kSteerScale);
  EXPECT_NEAR(out->speed_mps, in.speed_mps, kSpeedScale);
  EXPECT_NEAR(out->accel_mps2, in.accel_mps2, kAccelScale);
  EXPECT_EQ(out->gear, Gear::Reverse);
}

TEST(Protocol, SpeedCommandIsMagnitudeOnly)
{
  DriveCommand in;
  in.speed_mps = -3.0;  // caller bug: negative speed must never go on the wire
  const auto out = decode_drive(encode(in, 0));
  ASSERT_TRUE(out.has_value());
  EXPECT_DOUBLE_EQ(out->speed_mps, 0.0);
}

TEST(Protocol, ValuesSaturateInsteadOfWrapping)
{
  DriveCommand in;
  in.steer_rad = 100.0;  // far beyond int16 range at 0.001 rad/bit
  in.speed_mps = 1e6;
  const auto out = decode_drive(encode(in, 0));
  ASSERT_TRUE(out.has_value());
  EXPECT_NEAR(out->steer_rad, 32.767, 1e-9);
  EXPECT_NEAR(out->speed_mps, 655.35, 1e-9);
}

TEST(Protocol, FeedbackRoundTrip)
{
  SpeedFeedback s{1.23, Gear::Drive, flags::kGearChangeRejected};
  const auto s_out = decode_speed(encode(s, 9));
  ASSERT_TRUE(s_out.has_value());
  EXPECT_NEAR(s_out->speed_mps, 1.23, kSpeedScale);
  EXPECT_EQ(s_out->gear, Gear::Drive);
  EXPECT_EQ(s_out->flags, flags::kGearChangeRejected);

  const auto st_out = decode_steer(encode(SteerFeedback{0.5}, 9));
  ASSERT_TRUE(st_out.has_value());
  EXPECT_NEAR(st_out->steer_rad, 0.5, kSteerScale);
}

TEST(Protocol, CorruptedFrameIsRejected)
{
  auto p = encode(DriveCommand{0.1, 1.0, 0.0, Gear::Drive}, 3);
  p[2] ^= 0x01;  // flip one bit
  EXPECT_FALSE(decode_drive(p).has_value());
}

TEST(Protocol, InvalidGearIsRejected)
{
  Payload p{};
  p[5] = 42;
  seal(p, 0);
  EXPECT_FALSE(decode_drive(p).has_value());
}

TEST(Protocol, CounterCheckerDetectsDropsAndWraps)
{
  CounterChecker c;
  EXPECT_TRUE(c.accept(14));
  EXPECT_TRUE(c.accept(15));
  EXPECT_TRUE(c.accept(0));   // wraps 15 -> 0
  EXPECT_FALSE(c.accept(2));  // 1 was dropped
  EXPECT_TRUE(c.accept(3));
  EXPECT_FALSE(c.accept(3));  // repeated / stale
}
