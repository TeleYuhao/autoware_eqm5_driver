// Copyright 2026 EQM5 driver development
//
// SocketCAN 硬件接口（hw_interface 模块）。
// 参考同车交付的 can_board_driver/src/CanbusDevice.cpp:20-54：
//   socket(AF_CAN, SOCK_RAW, CAN_RAW) -> if_nametoindex -> bind(iface)。
// 差异：本驱动加装 CAN_RAW_FILTER 只收协议帧，并用 poll 超时支持优雅退出。

#ifndef EQM5_ULTRASONIC__HW_INTERFACE__CAN_INTERFACE_HPP_
#define EQM5_ULTRASONIC__HW_INTERFACE__CAN_INTERFACE_HPP_

#include <linux/can.h>

#include <cstdint>
#include <string>
#include <vector>

#include "eqm5_ars408/hw_interface/can_transport.hpp"

namespace eqm5_ars408
{

class CanInterface : public CanTransport
{
public:
  CanInterface() = default;
  ~CanInterface() override;
  CanInterface(const CanInterface &) = delete;
  CanInterface & operator=(const CanInterface &) = delete;

  // 打开 ifname 上的 raw socket，并按 accept_ids（标准帧 11bit ID）装过滤器。
  bool open(const std::string & ifname, const std::vector<std::uint32_t> & accept_ids);
  void close();

  bool is_open() const override { return fd_ >= 0; }
  int fd() const override { return fd_; }
  const std::string & name() const override { return ifname_; }

  // 阻塞至多 timeout_ms。收到经典数据帧时填充 frame 返回 true；超时/出错返回 false。
  // 远程帧与错误帧被静默丢弃（不计入返回）。
  bool read_frame(struct can_frame & frame, int timeout_ms) override;

private:
  int fd_ = -1;
  std::string ifname_;
};

}  // namespace eqm5_ars408

#endif  // EQM5_ULTRASONIC__HW_INTERFACE__CAN_INTERFACE_HPP_
