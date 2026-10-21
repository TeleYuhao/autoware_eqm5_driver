// Copyright 2026 EQM5 driver development
//
// 传输工厂：按 config 的 interface 字符串选择实现。
//   "can0" / "can1" ...  -> SocketCAN（原生 can 口）
//   "udp://4002"         -> UDP CANET 桥（CAN 网关把帧打成 13 字节发到本机端口）

#ifndef EQM5_ULTRASONIC__HW_INTERFACE__TRANSPORT_HPP_
#define EQM5_ULTRASONIC__HW_INTERFACE__TRANSPORT_HPP_

#include <memory>
#include <string>
#include <vector>

#include "eqm5_ars408/hw_interface/can_transport.hpp"

namespace eqm5_ars408
{

// 打开成功返回传输对象；失败返回 nullptr，error 填人类可读原因。
std::unique_ptr<CanTransport> open_transport(
  const std::string & interface, const std::vector<std::uint32_t> & accept_ids,
  std::string & error);

}  // namespace eqm5_ars408

#endif  // EQM5_ULTRASONIC__HW_INTERFACE__TRANSPORT_HPP_
