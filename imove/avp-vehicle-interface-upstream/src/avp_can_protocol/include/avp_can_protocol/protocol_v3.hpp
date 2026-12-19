// iMOVE V3 CAN-FD protocol extensions — branch imove-v3
//
// Extends avp_can_protocol with the V3 frame set (Fase F v4–v6).
// The upstream 0x100/0x200/0x201 frames are retained for steer+speed+gear.
// New frames add separate brake pressure control and a drive-mode watchdog.
//
// ENCODING NOTE (from actual upstream source, 2026-12-19):
//   - Little-endian (LSB first): put_u16/get_u16 as in protocol.hpp
//   - Rolling counter : byte 6, bits 3:0 (4-bit)
//   - XOR checksum    : byte 7, XOR of bytes 0–6
//
//  ID     Dir          Bytes  Signal
//  0x110  ROS -> car   0–1    steer_cmd     int16   0.001 rad (+ = left)
//                      2      steer_rate    uint8   0.02 rad/s per bit
//                      3      steer_mode    uint8   0=disable / 1=enable
//                      6      rolling_ctr   uint8   & 0x0F
//                      7      XOR checksum
//  0x111  ROS -> car   0–1    brake_pres    uint16  0.01 bar per bit  (0–10000 = 0–100 bar)
//                      2      jerk_lim      uint8   0.05 m/s^3 per bit
//                      3      brake_mode    uint8   0=release / 1=press / 2=EPB
//                      6      rolling_ctr
//                      7      XOR checksum
//  0x112  ROS -> car   0–1    speed_cmd     uint16  0.01 m/s per bit
//                      2      accel_lim     uint8   0.05 m/s^2 per bit
//                      3      gear_cmd      uint8   Gear enum (from protocol.hpp)
//                      6      rolling_ctr
//                      7      XOR checksum
//  0x113  ROS -> car   0      drive_mode    uint8   0=manual / 1=supervised / 2=L4
//  (WATCHDOG)          1      estop         uint8   1=emergency stop
//                      2      rolling_ctr   uint8   full 8-bit (wraps 0–255)
//                      3      XOR(byte0..2) uint8
//                      Interval: 20 ms. MCU timeout: 50 ms -> MRC + EPB.
//  0x210  car -> ROS   0–1    steer_actual  int16   0.001 rad
//                      2      steer_status  uint8   flags
//                      6      rolling_ctr
//                      7      XOR checksum
//  0x211  car -> ROS   0–1    brake_actual  uint16  0.01 bar per bit
//                      2      flags         uint8   bit0=EPB / bit1=MRC / bit2=overtemp
//                      6      rolling_ctr
//                      7      XOR checksum
//  0x212  car -> ROS   0–1    speed_actual  uint16  0.01 m/s per bit
//                      2      gear_actual   uint8   Gear enum
//                      3      flags         uint8   bit1=cmd_timeout / bit2=bad_frame
//                      6      rolling_ctr
//                      7      XOR checksum

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include "avp_can_protocol/protocol.hpp"  // for Gear, Payload, to_i16, to_u16, to_u8

namespace avp_can_protocol::v3
{

// ---- Frame IDs ----
constexpr uint32_t kSteerCmdId   = 0x110;
constexpr uint32_t kBrakeCmdId   = 0x111;
constexpr uint32_t kSpeedCmdId   = 0x112;
constexpr uint32_t kDriveModeId  = 0x113;  // watchdog

constexpr uint32_t kSteerFbId    = 0x210;
constexpr uint32_t kBrakeFbId    = 0x211;
constexpr uint32_t kSpeedFbId    = 0x212;

// ---- V3 kinematic limits (from meccanica.py, BASSA — design estimate) ----
constexpr double kMaxSteerRad     = 0.698;   // ±40 deg
constexpr double kMaxSpeedMps     = 8.33;    // 30 km/h ODD
constexpr double kMaxBrakeBar     = 100.0;   // 0–100 bar frame; MCU clamps at 80 bar op.
constexpr double kMaxAccelMps2    = 2.99;
constexpr double kMaxDecelMps2    = 8.83;    // 0.90 g
constexpr int    kWatchdogMs      = 50;      // MCU timeout for 0x113
constexpr int    kCmdPeriodMs     = 20;      // Autoware -> MCU send interval

// ---- Scales (match upstream where possible) ----
constexpr double kSteerScale      = 0.001;   // rad / bit  (== upstream kSteerScale)
constexpr double kSpeedScaleV3    = 0.01;    // m/s / bit  (== upstream kSpeedScale)
constexpr double kBrakeScale      = 0.01;    // bar / bit
constexpr double kAccelScaleV3    = 0.05;    // m/s^2 / bit (== upstream kAccelScale)
constexpr double kSteerRateScale  = 0.02;    // (rad/s) / bit
constexpr double kJerkScale       = 0.05;    // (m/s^3) / bit

// ---- Flags ----
namespace brake_flags {
  constexpr uint8_t kEPB        = 1 << 0;
  constexpr uint8_t kMRC        = 1 << 1;
  constexpr uint8_t kOvertemp   = 1 << 2;
}
namespace speed_flags {
  constexpr uint8_t kCmdTimeout = 1 << 1;  // matches upstream flags::kCommandTimeout
  constexpr uint8_t kBadFrame   = 1 << 2;  // matches upstream flags::kBadFrame
}

// ---- Encode helpers (little-endian, same as upstream put_u16) ----

inline uint8_t v3_xor(const Payload & p, int n_bytes = 7)
{
  uint8_t c = 0;
  for (int i = 0; i < n_bytes; ++i) {c ^= p[i];}
  return c;
}

inline void v3_seal(Payload & p, uint8_t counter_4bit)
{
  p[6] = counter_4bit & 0x0F;
  p[7] = v3_xor(p, 7);  // XOR of bytes 0–6
}

// 0x110 — STEER CMD
struct SteerCmd {
  double steer_rad{0.0};
  double steer_rate_rad_s{0.3};
  uint8_t mode{1};  // 1 = enabled
};

inline Payload encode_steer(const SteerCmd & c, uint8_t counter)
{
  Payload p{};
  const int16_t s_raw = to_i16(
    std::clamp(c.steer_rad, -kMaxSteerRad, kMaxSteerRad), kSteerScale);
  put_u16(p, 0, static_cast<uint16_t>(s_raw));
  p[2] = to_u8(c.steer_rate_rad_s, kSteerRateScale);
  p[3] = c.mode;
  v3_seal(p, counter);
  return p;
}

inline std::optional<SteerCmd> decode_steer_cmd(const Payload & p)
{
  if (p[7] != v3_xor(p, 7)) {return std::nullopt;}
  SteerCmd c;
  c.steer_rad = static_cast<int16_t>(get_u16(p, 0)) * kSteerScale;
  c.steer_rate_rad_s = p[2] * kSteerRateScale;
  c.mode = p[3];
  return c;
}

// 0x111 — BRAKE CMD
struct BrakeCmd {
  double pressure_bar{0.0};
  double jerk_lim{1.0};
  uint8_t mode{0};  // 0 = release
};

inline Payload encode_brake(const BrakeCmd & c, uint8_t counter)
{
  Payload p{};
  put_u16(p, 0, to_u16(std::clamp(c.pressure_bar, 0.0, kMaxBrakeBar), kBrakeScale));
  p[2] = to_u8(c.jerk_lim, kJerkScale);
  p[3] = c.mode;
  v3_seal(p, counter);
  return p;
}

inline std::optional<BrakeCmd> decode_brake_cmd(const Payload & p)
{
  if (p[7] != v3_xor(p, 7)) {return std::nullopt;}
  BrakeCmd c;
  c.pressure_bar = get_u16(p, 0) * kBrakeScale;
  c.jerk_lim = p[2] * kJerkScale;
  c.mode = p[3];
  return c;
}

// 0x112 — SPEED CMD (separato dal CMD_DRIVE upstream)
struct SpeedCmd {
  double speed_mps{0.0};
  double accel_lim{0.0};
  Gear gear{Gear::Park};
};

inline Payload encode_speed(const SpeedCmd & c, uint8_t counter)
{
  Payload p{};
  put_u16(p, 0, to_u16(std::min(c.speed_mps, kMaxSpeedMps), kSpeedScaleV3));
  p[2] = to_u8(c.accel_lim, kAccelScaleV3);
  p[3] = static_cast<uint8_t>(c.gear);
  v3_seal(p, counter);
  return p;
}

// 0x113 — DRIVE MODE (watchdog, 20 ms period, 50 ms MCU timeout -> MRC)
struct DriveMode {
  uint8_t mode{0};   // 0=manual / 1=supervised / 2=L4
  uint8_t estop{0};  // 1 = emergency stop
};

inline Payload encode_drive_mode(const DriveMode & c, uint8_t counter_8bit)
{
  Payload p{};
  p[0] = c.mode;
  p[1] = c.estop;
  p[2] = counter_8bit;  // 8-bit counter (not 4-bit) for watchdog reliability
  p[3] = p[0] ^ p[1] ^ p[2];
  // bytes 4–7 unused; leave as 0
  return p;
}

// ---- Feedback frames ----

struct SteerFbV3 {
  double steer_rad{0.0};
  uint8_t status{0};
};

inline std::optional<SteerFbV3> decode_steer_fb(const Payload & p)
{
  if (p[7] != v3_xor(p, 7)) {return std::nullopt;}
  SteerFbV3 f;
  f.steer_rad = static_cast<int16_t>(get_u16(p, 0)) * kSteerScale;
  f.status = p[2];
  return f;
}

struct BrakeFbV3 {
  double pressure_bar{0.0};
  uint8_t flags{0};
};

inline std::optional<BrakeFbV3> decode_brake_fb(const Payload & p)
{
  if (p[7] != v3_xor(p, 7)) {return std::nullopt;}
  BrakeFbV3 f;
  f.pressure_bar = get_u16(p, 0) * kBrakeScale;
  f.flags = p[2];
  return f;
}

struct SpeedFbV3 {
  double speed_mps{0.0};
  Gear gear{Gear::Park};
  uint8_t flags{0};
};

inline std::optional<SpeedFbV3> decode_speed_fb(const Payload & p)
{
  if (p[7] != v3_xor(p, 7)) {return std::nullopt;}
  SpeedFbV3 f;
  f.speed_mps = get_u16(p, 0) * kSpeedScaleV3;
  f.gear = static_cast<Gear>(p[2]);
  f.flags = p[3];
  return f;
}

}  // namespace avp_can_protocol::v3
