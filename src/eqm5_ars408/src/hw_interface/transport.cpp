#include "eqm5_ars408/hw_interface/transport.hpp"

#include <cstdlib>

#include "eqm5_ars408/hw_interface/can_interface.hpp"
#include "eqm5_ars408/hw_interface/udp_can_interface.hpp"

namespace eqm5_ars408
{

std::unique_ptr<CanTransport> open_transport(
  const std::string & interface, const std::vector<std::uint32_t> & accept_ids,
  std::string & error)
{
  static const std::string kUdpPrefix = "udp://";
  if (interface.rfind(kUdpPrefix, 0) == 0) {
    const char * port_str = interface.c_str() + kUdpPrefix.size();
    char * end = nullptr;
    const long port = std::strtol(port_str, &end, 10);
    if (end == port_str || *end != '\0' || port <= 0 || port > 65535) {
      error = "interface 非法（udp:// 后需为 1-65535 端口号）: " + interface;
      return nullptr;
    }
    auto udp = std::make_unique<UdpCanInterface>();
    if (!udp->open(static_cast<int>(port), accept_ids)) {
      error = "无法绑定 UDP 端口 " + std::to_string(port) + "（被占用或无权限）";
      return nullptr;
    }
    return udp;
  }

  auto can = std::make_unique<CanInterface>();
  if (!can->open(interface, accept_ids)) {
    error = "无法打开 CAN 接口 " + interface +
            "（接口不存在或未 up。可先执行: sudo ip link set " + interface +
            " up type can bitrate 500000）";
    return nullptr;
  }
  return can;
}

}  // namespace eqm5_ars408
