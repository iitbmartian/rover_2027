// The Bus on a Linux SocketCAN raw socket.
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <fstream>

#include "rover_can/bus.hpp"

namespace rover_can
{

int64_t stamp_or_now(int64_t kernel_ns)
{
  if (kernel_ns > 0) {
    return kernel_ns;
  }
  timespec now{};  // no kernel stamp: the realtime clock now, never 0
  clock_gettime(CLOCK_REALTIME, &now);
  return static_cast<int64_t>(now.tv_sec) * 1000000000 + now.tv_nsec;
}
namespace
{

constexpr std::size_t kBurst = 64;  // most frames of one recvmmsg

bool is_lost(int error)
{
  return error == ENETDOWN || error == ENODEV || error == ENXIO || error == EBADF;
}

class SocketCan : public Bus
{
public:
  explicit SocketCan(int fd)
  : fd_(fd)
  {
    // Built once, so receiving allocates nothing.
    for (std::size_t i = 0; i < kBurst; ++i) {
      iov_[i] = {&frames_[i], sizeof(can_frame)};
      messages_[i] = {};
      messages_[i].msg_hdr.msg_iov = &iov_[i];
      messages_[i].msg_hdr.msg_iovlen = 1;
      messages_[i].msg_hdr.msg_control = control_[i].bytes;
    }
  }

  ~SocketCan() override {close(fd_);}

  bool receive(std::vector<Frame> & out, std::size_t max, int timeout_ms) override
  {
    pollfd waiting{fd_, POLLIN, 0};
    const int ready = poll(&waiting, 1, timeout_ms);
    if (ready <= 0) {
      return ready == 0 || errno == EINTR;
    }
    const std::size_t count = std::min(max, kBurst);
    for (std::size_t i = 0; i < count; ++i) {
      messages_[i].msg_hdr.msg_controllen = sizeof(control_[i].bytes);  // the kernel overwrites it
    }
    const int got = recvmmsg(
      fd_, messages_, static_cast<unsigned int>(count), MSG_DONTWAIT, nullptr);
    if (got < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        // poll would return at once for ever if an error stayed on the socket
        return (waiting.revents & (POLLERR | POLLHUP | POLLNVAL)) == 0;
      }
      return false;
    }
    for (int i = 0; i < got; ++i) {
      take(i, out);
    }
    return true;
  }

  bool more_waiting() const override
  {
    int next = 0;  // FIONREAD on a datagram socket: size of the next frame, 0 if none
    return ioctl(fd_, FIONREAD, &next) == 0 && next > 0;
  }

  SendResult send(const Frame & frame) override
  {
    can_frame raw{};
    raw.can_id = frame.id & CAN_SFF_MASK;
    raw.can_dlc = static_cast<uint8_t>(std::min<std::size_t>(frame.length, kMaxData));
    std::memcpy(raw.data, frame.data.data(), raw.can_dlc);
    if (::send(fd_, &raw, sizeof(raw), MSG_DONTWAIT) == static_cast<ssize_t>(sizeof(raw))) {
      return SendResult::kSent;
    }
    // ENOBUFS and EAGAIN: the queue behind the one transmit buffer in use is full.
    return is_lost(errno) ? SendResult::kLost : SendResult::kBusy;
  }

  uint64_t dropped() const override {return dropped_;}
  uint64_t error_frames() const override {return errors_;}
  bool bus_off() const override {return bus_off_;}
  int error_level() const override {return level_;}
  uint64_t other_frames() const override {return other_;}

private:
  void take(int index, std::vector<Frame> & out)
  {
    msghdr & header = messages_[index].msg_hdr;
    int64_t stamp_ns = 0;
    for (cmsghdr * c = CMSG_FIRSTHDR(&header); c != nullptr; c = CMSG_NXTHDR(&header, c)) {
      if (c->cmsg_level != SOL_SOCKET) {
        continue;
      }
      if (c->cmsg_type == SCM_TIMESTAMPNS) {
        timespec time{};
        std::memcpy(&time, CMSG_DATA(c), sizeof(time));
        stamp_ns = static_cast<int64_t>(time.tv_sec) * 1000000000 + time.tv_nsec;
      } else if (c->cmsg_type == SO_RXQ_OVFL) {
        uint32_t total = 0;  // since the socket was opened
        std::memcpy(&total, CMSG_DATA(c), sizeof(total));
        dropped_ = total;
      }
    }

    stamp_ns = stamp_or_now(stamp_ns);

    const can_frame & raw = frames_[index];
    if (messages_[index].msg_len < sizeof(can_frame)) {
      return;
    }
    if (raw.can_id & CAN_ERR_FLAG) {
      ++errors_;
      if (raw.can_id & CAN_ERR_BUSOFF) {
        bus_off_ = true;
      }
      if (raw.can_id & CAN_ERR_RESTARTED) {
        bus_off_ = false;
        level_ = 0;
      }
      if (raw.can_id & CAN_ERR_CRTL) {
        take_level(raw.data[1]);
      }
      return;
    }
    bus_off_ = false;  // a frame got through
    if (raw.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG)) {
      ++other_;
      return;
    }
    Frame frame;
    frame.id = static_cast<uint16_t>(raw.can_id & CAN_SFF_MASK);
    frame.length = static_cast<uint8_t>(std::min<std::size_t>(raw.can_dlc, kMaxData));
    std::memcpy(frame.data.data(), raw.data, frame.length);
    frame.stamp_ns = stamp_ns;
    out.push_back(frame);
  }

  void take_level(uint8_t state)
  {
    if (state & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE)) {
      level_ = 2;
    } else if (state & (CAN_ERR_CRTL_RX_WARNING | CAN_ERR_CRTL_TX_WARNING)) {
      level_ = 1;
    } else if (state & CAN_ERR_CRTL_ACTIVE) {
      level_ = 0;
    }
  }

  struct Control
  {
    alignas(cmsghdr) char bytes[CMSG_SPACE(sizeof(timespec)) + CMSG_SPACE(sizeof(uint32_t))];
  };

  int fd_;
  can_frame frames_[kBurst]{};
  iovec iov_[kBurst]{};
  mmsghdr messages_[kBurst]{};
  Control control_[kBurst]{};
  std::atomic<uint64_t> dropped_{0};
  std::atomic<uint64_t> errors_{0};
  std::atomic<bool> bus_off_{false};
  std::atomic<int> level_{0};
  std::atomic<uint64_t> other_{0};
};

}  // namespace

std::unique_ptr<Bus> open_socket_can(const SocketOptions & options, std::string & why)
{
  if (options.channel.empty() || options.channel.size() >= IFNAMSIZ) {
    why = "bad interface name '" + options.channel + "'";
    return nullptr;
  }
  const int fd = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  const auto fail = [&](const std::string & what) {
      why = options.channel + ": " + what;
      if (fd >= 0) {
        close(fd);
      }
      return nullptr;
    };
  const auto system_error = [&](const char * what) {
      return fail(std::string(what) + ": " + std::strerror(errno));
    };
  if (fd < 0) {
    return system_error("socket");
  }

  ifreq request{};
  std::memcpy(request.ifr_name, options.channel.c_str(), options.channel.size());
  if (ioctl(fd, SIOCGIFINDEX, &request) < 0) {
    return system_error("no such interface");
  }
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = request.ifr_ifindex;
  if (ioctl(fd, SIOCGIFFLAGS, &request) < 0) {
    return system_error("interface flags");
  }
  if ((request.ifr_flags & IFF_UP) == 0) {
    return fail("interface is down");  // binding would succeed and then carry nothing
  }

  // Past net.core.rmem_max only with CAP_NET_ADMIN. A smaller buffer still works.
  const int size = options.rx_buffer;
  if (setsockopt(fd, SOL_SOCKET, SO_RCVBUFFORCE, &size, sizeof(size)) < 0) {
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
  }
  const int on = 1;
  if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) < 0) {
    return system_error("kernel timestamps");
  }
  if (setsockopt(fd, SOL_SOCKET, SO_RXQ_OVFL, &on, sizeof(on)) < 0) {
    return system_error("drop count");
  }
  const can_err_mask_t errors = CAN_ERR_MASK;
  if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof(errors)) < 0) {
    return system_error("error filter");
  }
  if (!options.node_ids.empty()) {
    // All types of one node, standard data frames only.
    const canid_t type_bits = (1u << options.id_shift) - 1u;
    std::vector<can_filter> filters;
    for (const uint16_t node : options.node_ids) {
      filters.push_back(
        {(static_cast<canid_t>(node) << options.id_shift) & CAN_SFF_MASK,
          (CAN_SFF_MASK & ~type_bits) | CAN_EFF_FLAG | CAN_RTR_FLAG});
    }
    if (setsockopt(
        fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
        static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0)
    {
      return system_error("id filters");
    }
  }
  if (bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
    return system_error("bind");
  }
  return std::make_unique<SocketCan>(fd);
}

uint64_t adapter_lost(const std::string & channel)
{
  uint64_t total = 0;
  for (const char * name : {"rx_over_errors", "rx_dropped", "rx_fifo_errors"}) {
    std::ifstream file("/sys/class/net/" + channel + "/statistics/" + name);
    uint64_t value = 0;
    if (file >> value) {
      total += value;
    }
  }
  return total;
}

}  // namespace rover_can
