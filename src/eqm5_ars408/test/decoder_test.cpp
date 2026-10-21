// ARS408 解码器合成帧测试。期望值全部手算，公式与原厂 radarparser.cpp 一致。

#include <cassert>
#include <cmath>
#include <cstdio>

#include "eqm5_ars408/decoder/ars408_decoder.hpp"

using eqm5_ars408::Ars408Decoder;

static bool near(float a, float b) { return std::fabs(a - b) < 1e-4F; }

int main()
{
  Ars408Decoder dec(0x600);
  const auto & objs = dec.objects();

  // ---- A: 0x60B 全零数据（除 id/rcs）：各物理量 = offset 最小值 ----
  {
    const std::uint8_t d[8] = {0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2A};
    assert(!dec.decode(0x60B, d));
    const auto & o = objs[5];
    assert(o.is_update);
    assert(near(o.longitude_dist, -500.0F));
    assert(near(o.lateral_dist, -204.6F));
    assert(near(o.longitude_vel, -128.0F));
    assert(near(o.lateral_vel, -64.0F));
    assert(near(o.rcs, -64.0F + 0.5F * 0x2A));
    assert(o.dyn_prop == 0);
    assert(o.obstacle_id == 5);
  }

  // ---- B: 0x60B 非零位组合（手算见注释）----
  {
    // b1=0x08(bit4), b2=0x10(bit5), b3=0x01(bit1), b4=0x02(bit2), b5=0xC0(bit7,8), b6=0x7C(bit3-6)
    const std::uint8_t d[8] = {0x05, 0x08, 0x10, 0x01, 0x02, 0xC0, 0x7C, 0x00};
    dec.decode(0x60B, d);
    const auto & o = objs[5];
    // distLong raw = b2.4..8(0) + b1.1..8(bit4=256) = 258
    assert(near(o.longitude_dist, -500.0F + 0.2F * 258));
    // distLat raw = b3.1(1) + b2.1..3(0) = 1
    assert(near(o.lateral_dist, -204.6F + 0.2F * 1));
    // vrelLong raw = b5.7,8(1+2) + b4.1..8(bit2=8) = 11
    assert(near(o.longitude_vel, -128.0F + 0.25F * 11));
    // vrelLat raw = b6.6(1) + b6.7(2) + b5.1..6(0) = 3（0x7C = 0111 1100，bits3-7）
    assert(near(o.lateral_vel, -64.0F + 0.25F * 3));
    // dynProp = b6.1..3 → bit3=1 → 4
    assert(o.dyn_prop == 4);
    assert(near(o.rcs, -64.0F));
  }

  // ---- C: 0x60A 数量帧触发周期完成 ----
  {
    const std::uint8_t d[8] = {0x01, 0, 0, 0, 0, 0, 0, 0};
    assert(dec.decode(0x60A, d));
    assert(dec.nof_objects() == 1);
  }

  // ---- D: 0x60C 质量（rms 档位 + meas_state/prob）----
  {
    const std::uint8_t d[8] = {0x05, 0xF0, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00};
    dec.decode(0x60C, d);
    const auto & o = objs[5];
    // b1=0xF0 → bit5..8 = 2+4+8+16 = 30
    assert(o.dis_long_rms == 30);
    // b2=0x3C → bit3..6 = 2+4+8+16 = 30
    assert(o.vrel_long_rms == 30);
    assert(o.meas_state == 0);  // b6=0：bit5=0,bit4=0,bit3=0 → 已删除
    assert(o.prob_of_exist == 0);
  }
  {
    // b6=0x24 → bit3=1（新建）、bit6=1（prob=1）
    const std::uint8_t d[8] = {0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x00};
    dec.decode(0x60C, d);
    assert(objs[5].meas_state == 1);
    assert(objs[5].prob_of_exist == 1);
  }
  {
    // meas_state 三位域（byte7 bits3-5）回归：3=预测、5=合并新建。
    // 旧万集嵌套解法此两值会被错报成 2/4（读了保留位 bit1/bit2）。
    const std::uint8_t d3[8] = {0x05, 0, 0, 0, 0, 0, 0x0C, 0};  // bits3-5=011
    dec.decode(0x60C, d3);
    assert(objs[5].meas_state == 3);  // 预测
    const std::uint8_t d5[8] = {0x05, 0, 0, 0, 0, 0, 0x14, 0};  // bits3-5=101
    dec.decode(0x60C, d5);
    assert(objs[5].meas_state == 5);  // 合并新建
    assert(objs[5].prob_of_exist == 0);
  }
  {
    // rms 跨字节拼接回归（2026-10-15 修正高位字节）：各字段拉满验证位权。
    // d1=0x07: bits1-3=7；d2=0xC1: bit1=1、bits7-8=3；d3=0xFF: bits1-4=15、bits5-8=15；
    // d4=0x8F: bits1-2=3、bits3-7=3、bit8=1；d5=0xE0: bits6-8=7；d6=0x0C: meas=3
    const std::uint8_t d[8] = {0x05, 0x07, 0xC1, 0xFF, 0x8F, 0xE0, 0x0C, 0x00};
    dec.decode(0x60C, d);
    const auto & o = objs[5];
    assert(o.dis_long_rms == 0);     // d1 bits4-8 = 0
    assert(o.vrel_long_rms == 0);    // d2 bits2-6 = 0
    assert(o.dis_lat_rms == 31);     // (d1bits1-3=7)<<2 | (d2bits7-8=3)
    assert(o.vrel_lat_rms == 31);    // (d2bit1=1)<<4 | (d3bits5-8=15)
    assert(o.are_long_rms == 31);    // (d3bits1-4=15)<<1 | (d4bit8=1)
    assert(o.are_lat_rms == 3);      // d4 bits3-7（此字段未改，原厂本就正确）
    assert(o.orientation_angle_rms == 31);  // (d4bits1-2=3)<<3 | (d5bits6-8=7)
    assert(o.meas_state == 3);
  }

  // ---- E: 0x60D 扩展（分类/朝向/加速度/尺寸）----
  {
    // b3=0x05(bit1,bit3) → 分类 5；b5=0x80(bit8) → 朝向 raw=2；b2=0x40(bit7)
    const std::uint8_t d[8] = {0x05, 0x00, 0x40, 0x05, 0x00, 0x80, 0x0A, 0x0D};
    dec.decode(0x60D, d);
    const auto & o = objs[5];
    assert(o.obstacle_class == 5);
    assert(near(o.orientation_angle, -180.0F + 0.4F * 2));
    // areLong raw = (b1全8位=0)<<3 | b2bits6-8(=2) = 2（2026-10-15 修正后）
    assert(near(o.are_long, -10.0F + 0.01F * 2));
    // areLat raw = (b2bits1-5=0)<<4 | b3bits5-8(0x05→0) = 0
    assert(near(o.are_lat, -2.5F));
    assert(near(o.length, 0.2F * 0x0A));
    assert(near(o.width, 0.2F * 0x0D));
  }
  {
    // 0x60D 加速度跨字节拼接回归（2026-10-15 修正高位字节）：
    // d1=0xFF、d2=0xFF、d3=0xF8
    const std::uint8_t d[8] = {0x05, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00};
    dec.decode(0x60D, d);
    const auto & o = objs[5];
    // areLong raw = (0xFF)<<3 | (d2bits6-8=7) = 2047
    assert(near(o.are_long, -10.0F + 0.01F * 2047));
    // areLat raw = (d2bits1-5=31)<<4 | (d3bits5-8=15) = 511
    assert(near(o.are_lat, -2.5F + 0.01F * 511));
    assert(o.obstacle_class == 0);  // d3 bits1-3 = 0（不再与加速度重叠）
  }

  // ---- F: 0x60E 区域位域 ----
  {
    const std::uint8_t d[8] = {0x05, 0xAB, 0, 0, 0, 0, 0, 0};
    dec.decode(0x60E, d);
    assert(objs[5].coll_det_region_bitfield == 0xAB);
  }

  // ---- G: 非 base 帧被忽略 ----
  {
    const std::uint8_t d[8] = {0x05, 0, 0, 0, 0, 0, 0, 0};
    assert(!dec.decode(0x62A, d));  // SRR/其他雷达的帧
    assert(!dec.decode(0x601, d));  // cluster 帧（本驱动不解析）
  }

  // ---- H: 更新标志生命周期 ----
  {
    assert(objs[5].is_update);
    dec.clear_update_flags();
    assert(!objs[5].is_update);
    // 只来质量帧不置位（原厂语义：0x60C/0x60D/0x60E 不点亮发布标志）
    const std::uint8_t d[8] = {0x07, 0, 0, 0, 0, 0, 0, 0};
    dec.decode(0x60C, d);
    assert(!objs[7].is_update);
  }

  // ---- I: id_base=0x610 的实例收 0x61x ----
  {
    Ars408Decoder dec2(0x610);
    const std::uint8_t d[8] = {0x01, 0, 0, 0, 0, 0, 0, 0};
    assert(dec2.decode(0x61A, d));
    assert(!dec2.decode(0x60A, d));
  }

  std::printf("ars408 decoder selftest: 12 组断言全部通过\n");
  return 0;
}
