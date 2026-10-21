// Copyright 2026 EQM5 driver development
//
// CAN 传输抽象基类：SocketCAN 与 UDP CANET 桥共用同一收包接口，
// 节点按 config 里的 interface 字符串选择实现（见 transport.hpp 工厂）。

#ifndef EQM5_ULTRASONIC__HW_INTERFACE__CAN_TRANSPORT_HPP_
#define EQM5_ULTRASONIC__HW_INTERFACE__CAN_TRANSPORT_HPP_

#include <linux/can.h>

#include <string>

namespace eqm5_ars408
{

class CanTransport
{
public:
  virtual ~CanTransport() = default;

  virtual bool is_open() const = 0;
  virtual int fd() const = 0;  // 供节点 poll 统一等待
  virtual const std::string & name() const = 0;  // 日志用（接口名或 udp://端口）

  // 阻塞至多 timeout_ms。收到协议相关的经典数据帧时填充 frame 返回 true；
  // 超时/出错返回 false。实现内部过滤非协议 ID（等价 SocketCAN 的内核过滤器）。
  virtual bool read_frame(struct can_frame & frame, int timeout_ms) = 0;
};

}  // namespace eqm5_ars408

#endif  // EQM5_ULTRASONIC__HW_INTERFACE__CAN_TRANSPORT_HPP_
