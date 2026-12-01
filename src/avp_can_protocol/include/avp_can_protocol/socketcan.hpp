// Minimal RAII wrapper around a Linux SocketCAN raw socket (non-blocking).
#pragma once

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

#include <cerrno>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "avp_can_protocol/protocol.hpp"

namespace avp_can_protocol
{

struct Frame
{
  uint32_t id{0};
  Payload data{};
};

class SocketCan
{
public:
  // Only frames whose ID is in `rx_ids` are delivered (kernel-side filter).
  SocketCan(const std::string & iface, const std::vector<uint32_t> & rx_ids)
  {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) {fail("socket");}

    std::vector<can_filter> filters;
    for (auto id : rx_ids) {
      filters.push_back({id, CAN_SFF_MASK});
    }
    if (::setsockopt(
        fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
        static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0)
    {
      fail("setsockopt(CAN_RAW_FILTER)");
    }

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, iface.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
      fail("ioctl(SIOCGIFINDEX) for '" + iface + "' -- did you run scripts/setup_vcan.sh?");
    }

    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {fail("bind");}

    ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);
  }

  ~SocketCan()
  {
    if (fd_ >= 0) {::close(fd_);}
  }

  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;

  bool send(uint32_t id, const Payload & data)
  {
    can_frame f{};
    f.can_id = id;
    f.can_dlc = 8;
    std::memcpy(f.data, data.data(), 8);
    return ::write(fd_, &f, sizeof(f)) == static_cast<ssize_t>(sizeof(f));
  }

  // Returns the next pending frame, or nullopt if none is waiting.
  std::optional<Frame> receive()
  {
    can_frame f{};
    const auto n = ::read(fd_, &f, sizeof(f));
    if (n != static_cast<ssize_t>(sizeof(f)) || f.can_dlc != 8) {return std::nullopt;}
    Frame out;
    out.id = f.can_id & CAN_SFF_MASK;
    std::memcpy(out.data.data(), f.data, 8);
    return out;
  }

private:
  [[noreturn]] void fail(const std::string & what)
  {
    const std::string msg = what + ": " + std::strerror(errno);
    if (fd_ >= 0) {::close(fd_);}
    fd_ = -1;
    throw std::runtime_error(msg);
  }

  int fd_{-1};
};

}  // namespace avp_can_protocol
