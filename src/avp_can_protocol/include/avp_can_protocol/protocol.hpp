// CAN protocol shared by the vehicle interface (ROS side) and the mock vehicle (car side).
//
// Classic CAN, 8-byte frames, little-endian signals. Every frame ends with a
// 4-bit rolling counter (byte 6) and an XOR checksum (byte 7) so either end can
// detect dropped, stale or corrupted frames -- the same idea real drive-by-wire
// kits use.
//
//  ID     Dir            Bytes  Signal
//  0x100  ROS -> car     0-1    steer_cmd   int16   0.001 rad   (+ = left)
//  (CMD_DRIVE)           2-3    speed_cmd   uint16  0.01 m/s    (magnitude only;
//                                                                direction = gear)
//                        4      accel_cmd   uint8   0.05 m/s^2  (magnitude limit)
//                        5      gear_cmd    uint8   Gear enum
//  0x200  car -> ROS     0-1    speed       uint16  0.01 m/s    (magnitude only!)
//  (FB_SPEED)            2      gear        uint8   Gear enum (actual)
//                        3      flags       uint8   Flags bitfield
//  0x201  car -> ROS     0-1    steer       int16   0.001 rad
//  (FB_STEER)
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace avp_can_protocol
{

constexpr uint32_t kCmdDriveId = 0x100;
constexpr uint32_t kFbSpeedId = 0x200;
constexpr uint32_t kFbSteerId = 0x201;

constexpr double kSteerScale = 0.001;  // rad per bit
constexpr double kSpeedScale = 0.01;   // m/s per bit
constexpr double kAccelScale = 0.05;   // m/s^2 per bit

enum class Gear : uint8_t { Park = 0, Reverse = 1, Neutral = 2, Drive = 3 };

inline const char * to_string(Gear g)
{
  switch (g) {
    case Gear::Park: return "P";
    case Gear::Reverse: return "R";
    case Gear::Neutral: return "N";
    case Gear::Drive: return "D";
  }
  return "?";
}

namespace flags
{
constexpr uint8_t kGearChangeRejected = 1 << 0;  // asked to shift while moving
constexpr uint8_t kCommandTimeout = 1 << 1;      // no valid CMD_DRIVE recently
constexpr uint8_t kBadFrame = 1 << 2;            // checksum / counter error seen
}  // namespace flags

using Payload = std::array<uint8_t, 8>;

struct DriveCommand
{
  double steer_rad{0.0};
  double speed_mps{0.0};  // >= 0
  double accel_mps2{0.0};  // >= 0, 0 = "use vehicle default"
  Gear gear{Gear::Park};
};

struct SpeedFeedback
{
  double speed_mps{0.0};  // >= 0 -- the car does NOT report direction here
  Gear gear{Gear::Park};
  uint8_t flags{0};
};

struct SteerFeedback
{
  double steer_rad{0.0};
};

// ---------- low-level helpers ----------

inline uint8_t checksum(const Payload & p)
{
  uint8_t c = 0;
  for (int i = 0; i < 7; ++i) {
    c ^= p[i];
  }
  return c;
}

inline void seal(Payload & p, uint8_t counter)
{
  p[6] = counter & 0x0F;
  p[7] = checksum(p);
}

inline bool checksum_ok(const Payload & p) {return checksum(p) == p[7];}
inline uint8_t counter_of(const Payload & p) {return p[6] & 0x0F;}

inline int16_t to_i16(double value, double scale)
{
  const double raw = std::round(value / scale);
  return static_cast<int16_t>(std::clamp(raw, -32768.0, 32767.0));
}

inline uint16_t to_u16(double value, double scale)
{
  const double raw = std::round(value / scale);
  return static_cast<uint16_t>(std::clamp(raw, 0.0, 65535.0));
}

inline uint8_t to_u8(double value, double scale)
{
  const double raw = std::round(value / scale);
  return static_cast<uint8_t>(std::clamp(raw, 0.0, 255.0));
}

inline void put_u16(Payload & p, int at, uint16_t v)
{
  p[at] = static_cast<uint8_t>(v & 0xFF);
  p[at + 1] = static_cast<uint8_t>(v >> 8);
}

inline uint16_t get_u16(const Payload & p, int at)
{
  return static_cast<uint16_t>(p[at] | (p[at + 1] << 8));
}

inline std::optional<Gear> gear_from_raw(uint8_t raw)
{
  if (raw > static_cast<uint8_t>(Gear::Drive)) {
    return std::nullopt;
  }
  return static_cast<Gear>(raw);
}

// ---------- encode ----------

inline Payload encode(const DriveCommand & c, uint8_t counter)
{
  Payload p{};
  put_u16(p, 0, static_cast<uint16_t>(to_i16(c.steer_rad, kSteerScale)));
  put_u16(p, 2, to_u16(c.speed_mps, kSpeedScale));
  p[4] = to_u8(c.accel_mps2, kAccelScale);
  p[5] = static_cast<uint8_t>(c.gear);
  seal(p, counter);
  return p;
}

inline Payload encode(const SpeedFeedback & f, uint8_t counter)
{
  Payload p{};
  put_u16(p, 0, to_u16(f.speed_mps, kSpeedScale));
  p[2] = static_cast<uint8_t>(f.gear);
  p[3] = f.flags;
  seal(p, counter);
  return p;
}

inline Payload encode(const SteerFeedback & f, uint8_t counter)
{
  Payload p{};
  put_u16(p, 0, static_cast<uint16_t>(to_i16(f.steer_rad, kSteerScale)));
  seal(p, counter);
  return p;
}

// ---------- decode (nullopt = reject the frame) ----------

inline std::optional<DriveCommand> decode_drive(const Payload & p)
{
  if (!checksum_ok(p)) {return std::nullopt;}
  const auto gear = gear_from_raw(p[5]);
  if (!gear) {return std::nullopt;}
  DriveCommand c;
  c.steer_rad = static_cast<int16_t>(get_u16(p, 0)) * kSteerScale;
  c.speed_mps = get_u16(p, 2) * kSpeedScale;
  c.accel_mps2 = p[4] * kAccelScale;
  c.gear = *gear;
  return c;
}

inline std::optional<SpeedFeedback> decode_speed(const Payload & p)
{
  if (!checksum_ok(p)) {return std::nullopt;}
  const auto gear = gear_from_raw(p[2]);
  if (!gear) {return std::nullopt;}
  SpeedFeedback f;
  f.speed_mps = get_u16(p, 0) * kSpeedScale;
  f.gear = *gear;
  f.flags = p[3];
  return f;
}

inline std::optional<SteerFeedback> decode_steer(const Payload & p)
{
  if (!checksum_ok(p)) {return std::nullopt;}
  SteerFeedback f;
  f.steer_rad = static_cast<int16_t>(get_u16(p, 0)) * kSteerScale;
  return f;
}

// Tracks a 4-bit rolling counter. Returns false if frames were skipped or repeated.
class CounterChecker
{
public:
  bool accept(uint8_t counter)
  {
    const bool ok = !last_ || counter == ((*last_ + 1) & 0x0F);
    last_ = counter;
    return ok;
  }
  void reset() {last_.reset();}

private:
  std::optional<uint8_t> last_;
};

}  // namespace avp_can_protocol
