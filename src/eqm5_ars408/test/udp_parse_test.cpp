// UdpCanInterface::parse_canet_datagram 合成数据报测试（无需网络/ROS）。
// 格式依据：drivers/radar_20231117 radardriver.cpp:196/210-223
//   byte0 通道 | byte1..4 ID 大端 | byte5..12 数据

#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "eqm5_ars408/hw_interface/udp_can_interface.hpp"

using eqm5_ars408::UdpCanInterface;

static void put_frame(std::vector<std::uint8_t> & buf, std::uint8_t ch, std::uint32_t id,
                      const std::uint8_t data[8])
{
  buf.push_back(ch);
  buf.push_back(static_cast<std::uint8_t>(id >> 24));
  buf.push_back(static_cast<std::uint8_t>(id >> 16));
  buf.push_back(static_cast<std::uint8_t>(id >> 8));
  buf.push_back(static_cast<std::uint8_t>(id));
  for (int i = 0; i < 8; ++i) {
    buf.push_back(data[i]);
  }
}

int main()
{
  const std::vector<std::uint32_t> accept{0x0D1, 0x0D5, 0x0D6, 0x0D7, 0x0D2, 0x0D3, 0x0D4};
  struct can_frame out[16];

  // 1) 单帧 0x0D1，数据递增
  {
    std::vector<std::uint8_t> buf;
    const std::uint8_t d[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    put_frame(buf, 0, 0x0D1, d);
    const std::size_t n = UdpCanInterface::parse_canet_datagram(buf.data(), buf.size(), accept,
                                                                out, 16);
    assert(n == 1);
    assert(out[0].can_id == 0x0D1);
    assert(out[0].can_dlc == 8);
    assert(std::memcmp(out[0].data, d, 8) == 0);
  }

  // 2) 一个数据报多帧，混入非协议 ID（0x0B4 底盘帧）应被过滤，顺序保持
  {
    std::vector<std::uint8_t> buf;
    const std::uint8_t d1[8] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x11, 0x22};
    const std::uint8_t d2[8] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80};
    const std::uint8_t dx[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    put_frame(buf, 0, 0x0B4, dx);  // 底盘帧，过滤
    put_frame(buf, 1, 0x0D1, d1);
    put_frame(buf, 1, 0x0D5, d2);
    put_frame(buf, 2, 0x0D1, d1);  // 同 ID 重复帧也要收
    const std::size_t n = UdpCanInterface::parse_canet_datagram(buf.data(), buf.size(), accept,
                                                                out, 16);
    assert(n == 3);
    assert(out[0].can_id == 0x0D1 && std::memcmp(out[0].data, d1, 8) == 0);
    assert(out[1].can_id == 0x0D5);
    assert(out[2].can_id == 0x0D1);
  }

  // 3) 尾部残包（长度非 13 倍数）被忽略，不越界
  {
    std::vector<std::uint8_t> buf;
    const std::uint8_t d[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    put_frame(buf, 0, 0x0D7, d);
    buf.push_back(0x99);
    buf.push_back(0x0D);
    buf.push_back(0xD1);
    const std::size_t n = UdpCanInterface::parse_canet_datagram(buf.data(), buf.size(), accept,
                                                                out, 16);
    assert(n == 1);
    assert(out[0].can_id == 0x0D7);
  }

  // 4) 空包 / 全非协议 ID / out_max 截断
  {
    assert(UdpCanInterface::parse_canet_datagram(nullptr, 0, accept, out, 16) == 0);
    std::vector<std::uint8_t> buf;
    const std::uint8_t dx[8] = {0};
    put_frame(buf, 0, 0x0B4, dx);
    put_frame(buf, 0, 0x0C0, dx);
    assert(UdpCanInterface::parse_canet_datagram(buf.data(), buf.size(), accept, out, 16) == 0);
    std::vector<std::uint8_t> buf2;
    const std::uint8_t d[8] = {1};
    put_frame(buf2, 0, 0x0D1, d);
    put_frame(buf2, 0, 0x0D5, d);
    assert(UdpCanInterface::parse_canet_datagram(buf2.data(), buf2.size(), accept, out, 1) == 1);
  }

  // 5) 大端序验证：ID 0x000000D1 逐字节恰为 00 00 00 D1
  {
    std::vector<std::uint8_t> buf;
    const std::uint8_t d[8] = {0};
    put_frame(buf, 0, 0x0D1, d);
    assert(buf[1] == 0x00 && buf[2] == 0x00 && buf[3] == 0x00 && buf[4] == 0xD1);
  }

  std::printf("udp_parse_test: 5 组断言全部通过\n");
  return 0;
}
