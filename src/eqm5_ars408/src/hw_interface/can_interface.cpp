// SocketCAN 实现（Linux only，JP5 车机即 Linux + SocketCAN）

#include "eqm5_ars408/hw_interface/can_interface.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace eqm5_ars408
{

CanInterface::~CanInterface() { close(); }

bool CanInterface::open(const std::string & ifname, const std::vector<std::uint32_t> & accept_ids)
{
  close();
  ifname_ = ifname;

  fd_ = socket(AF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    return false;
  }

  // 只收协议相关标准数据帧：mask 同时匹配 EFF/RTR 标志位 => 扩展帧与远程帧被排除
  std::vector<struct can_filter> filters;
  filters.reserve(accept_ids.size());
  for (const std::uint32_t id : accept_ids) {
    struct can_filter f;
    f.can_id = id & CAN_SFF_MASK;
    f.can_mask = CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_SFF_MASK;
    filters.push_back(f);
  }
  if (!filters.empty()) {
    setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
               static_cast<unsigned int>(sizeof(struct can_filter) * filters.size()));
  }

  struct sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = if_nametoindex(ifname.c_str());
  if (addr.can_ifindex == 0) {
    close();  // 接口不存在或未 up
    return false;
  }

  if (bind(fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    close();
    return false;
  }
  return true;
}

void CanInterface::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool CanInterface::read_frame(struct can_frame & frame, int timeout_ms)
{
  if (fd_ < 0) {
    return false;
  }

  struct pollfd pfd;
  pfd.fd = fd_;
  pfd.events = POLLIN;
  const int pr = ::poll(&pfd, 1, timeout_ms);
  if (pr <= 0) {
    return false;  // 超时或被信号打断
  }
  if ((pfd.revents & POLLIN) == 0) {
    return false;
  }

  const ssize_t n = ::read(fd_, &frame, sizeof(frame));
  if (n != static_cast<ssize_t>(sizeof(frame))) {
    return false;
  }
  if ((frame.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) != 0u) {
    return false;  // 错误帧/远程帧丢弃
  }
  return true;
}

}  // namespace eqm5_ars408
