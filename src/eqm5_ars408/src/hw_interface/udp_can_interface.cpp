// UDP CANET 桥传输实现（格式依据见头文件注释）。

#include "eqm5_ars408/hw_interface/udp_can_interface.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>

namespace eqm5_ars408
{

UdpCanInterface::~UdpCanInterface() { close(); }

bool UdpCanInterface::open(int port, const std::vector<std::uint32_t> & accept_ids)
{
  close();
  port_ = port;
  accept_ids_ = accept_ids;

  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) {
    return false;
  }
  const int reuse = 1;
  ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

  struct sockaddr_in addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (::bind(fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    close();
    return false;
  }
  // 非阻塞：超时统一交给 poll（节点主循环也在 poll fd）
  const int flags = ::fcntl(fd_, F_GETFL, 0);
  if (flags >= 0) {
    ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
  }

  name_ = "udp://" + std::to_string(port);
  return true;
}

void UdpCanInterface::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  pending_.clear();
}

std::size_t UdpCanInterface::parse_canet_datagram(
  const std::uint8_t * buf, std::size_t len, const std::vector<std::uint32_t> & accept_ids,
  struct can_frame * out, std::size_t out_max)
{
  std::size_t n = 0;
  for (std::size_t off = 0; off + kBytesPerFrame <= len && n < out_max; off += kBytesPerFrame) {
    // byte1..4 大端 ID（radardriver.cpp:214-217 的 ch[3-j] 逆操作）
    const std::uint32_t id = (static_cast<std::uint32_t>(buf[off + 1]) << 24) |
                             (static_cast<std::uint32_t>(buf[off + 2]) << 16) |
                             (static_cast<std::uint32_t>(buf[off + 3]) << 8) |
                             static_cast<std::uint32_t>(buf[off + 4]);
    if (std::find(accept_ids.begin(), accept_ids.end(), id) == accept_ids.end()) {
      continue;
    }
    struct can_frame f;
    std::memset(&f, 0, sizeof(f));
    f.can_id = id;
    f.can_dlc = 8;
    std::memcpy(f.data, buf + off + 5, 8);
    out[n++] = f;
  }
  return n;
}

bool UdpCanInterface::read_frame(struct can_frame & frame, int timeout_ms)
{
  if (fd_ < 0) {
    return false;
  }
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  for (;;) {
    if (!pending_.empty()) {
      frame = pending_.front();
      pending_.pop_front();
      return true;
    }

    const int remaining = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now())
        .count());
    if (remaining < 0) {
      return false;  // 超时
    }
    struct pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;
    const int pr = ::poll(&pfd, 1, remaining);
    if (pr < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    if (pr == 0) {
      return false;  // 超时
    }
    if ((pfd.revents & POLLIN) == 0) {
      continue;
    }

    std::uint8_t buf[1500];
    const ssize_t n = ::recvfrom(fd_, buf, sizeof(buf), 0, nullptr, nullptr);
    if (n <= 0) {
      continue;  // EAGAIN（并发消费后）等，重新 poll
    }
    struct can_frame frames[kMaxPending];
    const std::size_t got = parse_canet_datagram(
      buf, static_cast<std::size_t>(n), accept_ids_, frames, kMaxPending);
    for (std::size_t i = 0; i < got; ++i) {
      if (pending_.size() >= kMaxPending) {
        pending_.pop_front();  // 积压保护：丢最旧
      }
      pending_.push_back(frames[i]);
    }
    // 解析完（含 0 命中）回到循环头：有 pending 则返回，否则继续等剩余时间
  }
}

}  // namespace eqm5_ars408
