// Copyright 2026 EQM5 driver development
//
// UDP CANET 桥传输（hw_interface 模块）。
//
// 格式来源：drivers/radar_20231117/radar/radar_driver（万集毫米波驱动，
// 实车使用过）：CAN 网关把每条经典 CAN 帧封装成 13 字节，经 UDP 数据报发给
// 主机；一个数据报可含多条（长度恒为 13 的倍数，radardriver.cpp:196/210-223）：
//   byte 0      通道号（本驱动不区分，忽略）
//   byte 1..4   CAN ID，大端 32bit
//   byte 5..12  数据 8 字节
// 本驱动绑定本地端口收包（CANET 主动向主机发），不需要对端地址。

#ifndef EQM5_ULTRASONIC__HW_INTERFACE__UDP_CAN_INTERFACE_HPP_
#define EQM5_ULTRASONIC__HW_INTERFACE__UDP_CAN_INTERFACE_HPP_

#include "eqm5_ars408/hw_interface/can_transport.hpp"

#include <cstdint>
#include <deque>
#include <vector>

namespace eqm5_ars408
{

class UdpCanInterface : public CanTransport
{
public:
  UdpCanInterface() = default;
  ~UdpCanInterface() override;
  UdpCanInterface(const UdpCanInterface &) = delete;
  UdpCanInterface & operator=(const UdpCanInterface &) = delete;

  // 绑定 0.0.0.0:port 并按 accept_ids 过滤（标准帧 11bit ID 精确匹配）。
  bool open(int port, const std::vector<std::uint32_t> & accept_ids);
  void close();

  bool is_open() const override { return fd_ >= 0; }
  int fd() const override { return fd_; }
  const std::string & name() const override { return name_; }

  bool read_frame(struct can_frame & frame, int timeout_ms) override;

  // 解析一个 CANET 数据报，把 ID 命中 accept_ids 的帧写入 out（至多 out_max 条）。
  // 返回写入条数。纯函数，供单元测试（test/udp_parse_test.cpp）。
  static std::size_t parse_canet_datagram(
    const std::uint8_t * buf, std::size_t len, const std::vector<std::uint32_t> & accept_ids,
    struct can_frame * out, std::size_t out_max);

  static constexpr std::size_t kBytesPerFrame = 13;
  static constexpr std::size_t kMaxPending = 256;  // 单数据报解析后的待取帧上限

private:
  int fd_ = -1;
  int port_ = 0;
  std::string name_;
  std::vector<std::uint32_t> accept_ids_;
  std::deque<struct can_frame> pending_;
};

}  // namespace eqm5_ars408

#endif  // EQM5_ULTRASONIC__HW_INTERFACE__UDP_CAN_INTERFACE_HPP_
