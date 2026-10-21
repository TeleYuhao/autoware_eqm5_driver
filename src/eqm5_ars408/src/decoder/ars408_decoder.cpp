// ARS408 解码实现：位表达式与原厂 radarparser.cpp 逐项对应。
// B(d, n, k) = 第 n 字节（1 起）的第 k 位（1 起，LSB 编号），等价原厂 Byte.bitK。

#include "eqm5_ars408/decoder/ars408_decoder.hpp"

namespace eqm5_ars408
{

namespace
{
// 原厂 const_vars.h 物理量常量
constexpr float kDistRes = 0.2F;
constexpr float kDistLongMin = -500.0F;
constexpr float kDistLatMin = -204.6F;
constexpr float kVrelRes = 0.25F;
constexpr float kVrelLongMin = -128.0F;
constexpr float kVrelLatMin = -64.0F;
constexpr float kRcsRes = 0.5F;
constexpr float kRcsMin = -64.0F;
constexpr float kArelRes = 0.01F;
constexpr float kArelLongMin = -10.0F;
constexpr float kArelLatMin = -2.5F;
constexpr float kOrientationMin = -180.0F;
constexpr float kOrientationRes = 0.4F;
constexpr float kLengthRes = 0.2F;
constexpr float kWidthRes = 0.2F;

// B(d, n, k)：第 n 字节（0 起下标，与原厂 pData[n] 一致）的第 k 位（1 起，LSB 编号），
// 等价原厂 bN.byte=pData[N] 后取 bN.bitK。
inline std::uint32_t B(const std::uint8_t * d, int byte, int bit)
{
  return (static_cast<std::uint32_t>(d[byte]) >> (bit - 1)) & 1u;
}
}  // namespace

Ars408Decoder::Ars408Decoder(std::uint32_t id_base) : id_base_(id_base) {}

void Ars408Decoder::clear_update_flags()
{
  for (auto & o : objects_) {
    o.is_update = false;
  }
}

bool Ars408Decoder::decode(std::uint32_t can_id, const std::uint8_t * data)
{
  const std::uint32_t off = can_id - id_base_;  // 0x0A..0x0E 命中，其余忽略
  switch (off) {
    case 0x0A:
      return handle_count(data);
    case 0x0B:
      handle_general(data);
      return false;
    case 0x0C:
      handle_quality(data);
      return false;
    case 0x0D:
      handle_extended(data);
      return false;
    case 0x0E:
      handle_region(data);
      return false;
    default:
      return false;
  }
}

// 原厂 radarparser.cpp:126-134：数量帧 = 周期完成
bool Ars408Decoder::handle_count(const std::uint8_t * d)
{
  nof_objects_ = d[0];
  return true;
}

// 原厂 radarparser.cpp:135-170（0x60B Object General Information）
void Ars408Decoder::handle_general(const std::uint8_t * d)
{
  Ars408Object & o = objects_[d[0]];
  o.obstacle_id = d[0];
  o.longitude_dist = kDistLongMin + kDistRes *
    static_cast<std::uint32_t>((B(d, 2, 4) << 0) | (B(d, 2, 5) << 1) | (B(d, 2, 6) << 2) |
                               (B(d, 2, 7) << 3) | (B(d, 2, 8) << 4) | (B(d, 1, 1) << 5) |
                               (B(d, 1, 2) << 6) | (B(d, 1, 3) << 7) | (B(d, 1, 4) << 8) |
                               (B(d, 1, 5) << 9) | (B(d, 1, 6) << 10) | (B(d, 1, 7) << 11) |
                               (B(d, 1, 8) << 12));
  o.lateral_dist = kDistLatMin + kDistRes *
    static_cast<std::uint32_t>((B(d, 3, 1) << 0) | (B(d, 3, 2) << 1) | (B(d, 3, 3) << 2) |
                               (B(d, 3, 4) << 3) | (B(d, 3, 5) << 4) | (B(d, 3, 6) << 5) |
                               (B(d, 3, 7) << 6) | (B(d, 3, 8) << 7) | (B(d, 2, 1) << 8) |
                               (B(d, 2, 2) << 9) | (B(d, 2, 3) << 10));
  o.longitude_vel = kVrelLongMin + kVrelRes *
    static_cast<std::uint32_t>((B(d, 5, 7) << 0) | (B(d, 5, 8) << 1) | (B(d, 4, 1) << 2) |
                               (B(d, 4, 2) << 3) | (B(d, 4, 3) << 4) | (B(d, 4, 4) << 5) |
                               (B(d, 4, 5) << 6) | (B(d, 4, 6) << 7) | (B(d, 4, 7) << 8) |
                               (B(d, 4, 8) << 9));
  o.lateral_vel = kVrelLatMin + kVrelRes *
    static_cast<std::uint32_t>((B(d, 6, 6) << 0) | (B(d, 6, 7) << 1) | (B(d, 6, 8) << 2) |
                               (B(d, 5, 1) << 3) | (B(d, 5, 2) << 4) | (B(d, 5, 3) << 5) |
                               (B(d, 5, 4) << 6) | (B(d, 5, 5) << 7) | (B(d, 5, 6) << 8));
  o.rcs = kRcsMin + kRcsRes * static_cast<float>(d[7]);
  o.dyn_prop = static_cast<std::uint8_t>((B(d, 6, 1) << 0) | (B(d, 6, 2) << 1) | (B(d, 6, 3) << 2));
  o.is_update = true;
}

// 原厂 radarparser.cpp:171-248（0x60C Object Quality Information）
void Ars408Decoder::handle_quality(const std::uint8_t * d)
{
  Ars408Object & o = objects_[d[0]];
  o.obstacle_id = d[0];

  // meas_state：官方 DBC/ars_40X（object_list.hpp Obj_MeasState）为 byte7 bits3-5 三位域。
  // 2026-10-15 依 GSML radar_ros + ars_40X 交叉校验修正：原厂嵌套位选择把保留位
  // （byte7 bits1-2）读入，meas_state=3（预测）/5（合并新建）会被错报成 2/4。
  // 0=已删除 1=新建 2=已测量 3=预测 4=合并删除 5=合并新建
  o.meas_state = static_cast<std::uint8_t>((B(d, 6, 3) << 0) | (B(d, 6, 4) << 1) |
                                           (B(d, 6, 5) << 2));

  o.dis_long_rms = static_cast<std::uint8_t>((B(d, 1, 4) << 0) | (B(d, 1, 5) << 1) |
                                             (B(d, 1, 6) << 2) | (B(d, 1, 7) << 3) |
                                             (B(d, 1, 8) << 4));
  o.vrel_long_rms = static_cast<std::uint8_t>((B(d, 2, 2) << 0) | (B(d, 2, 3) << 1) |
                                              (B(d, 2, 4) << 2) | (B(d, 2, 5) << 3) |
                                              (B(d, 2, 6) << 4));
  // 以下四个字段 2026-10-15 修正跨字节拼接的高位字节（原厂高位错位到相邻信号的字节）：
  // DistLat_rms = byte2bits1-3(高) | byte3bits7-8(低)   [ars_40X Obj_DistLat_rms1/2]
  o.dis_lat_rms = static_cast<std::uint8_t>((B(d, 1, 1) << 2) | (B(d, 1, 2) << 3) |
                                            (B(d, 1, 3) << 4) | (B(d, 2, 7) << 0) |
                                            (B(d, 2, 8) << 1));
  // VrelLat_rms = byte3bit1(高) | byte4bits5-8(低)      [ars_40X Obj_VrelLat_rms1/2]
  o.vrel_lat_rms = static_cast<std::uint8_t>((B(d, 2, 1) << 4) | (B(d, 3, 5) << 0) |
                                             (B(d, 3, 6) << 1) | (B(d, 3, 7) << 2) |
                                             (B(d, 3, 8) << 3));
  // ArelLat_rms = byte5bits3-7（原厂此处本就正确，未改）
  o.are_lat_rms = static_cast<std::uint8_t>((B(d, 4, 3) << 0) | (B(d, 4, 4) << 1) |
                                            (B(d, 4, 5) << 2) | (B(d, 4, 6) << 3) |
                                            (B(d, 4, 7) << 4));
  // ArelLong_rms = byte4bits1-4(高) | byte5bit8(低)      [ars_40X Obj_ArelLong_rms1/2]
  o.are_long_rms = static_cast<std::uint8_t>((B(d, 3, 1) << 1) | (B(d, 3, 2) << 2) |
                                             (B(d, 3, 3) << 3) | (B(d, 3, 4) << 4) |
                                             (B(d, 4, 8) << 0));
  // Orientation_rms = byte5bits1-2(高) | byte6bits6-8(低) [ars_40X Obj_Orientation_rms1/2]
  o.orientation_angle_rms = static_cast<std::uint8_t>((B(d, 4, 1) << 3) | (B(d, 4, 2) << 4) |
                                                      (B(d, 5, 6) << 0) | (B(d, 5, 7) << 1) |
                                                      (B(d, 5, 8) << 2));
  o.prob_of_exist = static_cast<std::uint8_t>((B(d, 6, 6) << 0) | (B(d, 6, 7) << 1) |
                                              (B(d, 6, 8) << 2));
}

// 原厂 radarparser.cpp:249-327（0x60D Object Extended Information）
void Ars408Decoder::handle_extended(const std::uint8_t * d)
{
  Ars408Object & o = objects_[d[0]];
  o.obstacle_id = d[0];

  // 分类：b3.bit3(高位)/bit2/bit1(低位) → 0..7
  o.obstacle_class = static_cast<std::uint8_t>((B(d, 3, 3) << 2) | (B(d, 3, 2) << 1) |
                                               (B(d, 3, 1) << 0));
  o.orientation_angle = kOrientationMin + kOrientationRes *
    static_cast<std::uint32_t>((B(d, 5, 7) << 0) | (B(d, 5, 8) << 1) | (B(d, 4, 1) << 2) |
                               (B(d, 4, 2) << 3) | (B(d, 4, 3) << 4) | (B(d, 4, 4) << 5) |
                               (B(d, 4, 5) << 6) | (B(d, 4, 6) << 7) | (B(d, 4, 7) << 8) |
                               (B(d, 4, 8) << 9));
  o.length = kLengthRes * static_cast<float>(d[6]);
  o.width = kWidthRes * static_cast<float>(d[7]);
  // 2026-10-15 修正跨字节拼接的高位字节（原厂高位错位到相邻信号的字节，与
  // Class/ArelLat 重叠），按 ars_40X（object_3_extended 位域）：
  // ArelLong = byte2全8位(高) | byte3bits6-8(低)，11 位
  o.are_long = kArelLongMin + kArelRes *
    static_cast<std::uint32_t>((B(d, 1, 1) << 3) | (B(d, 1, 2) << 4) | (B(d, 1, 3) << 5) |
                               (B(d, 1, 4) << 6) | (B(d, 1, 5) << 7) | (B(d, 1, 6) << 8) |
                               (B(d, 1, 7) << 9) | (B(d, 1, 8) << 10) | (B(d, 2, 6) << 0) |
                               (B(d, 2, 7) << 1) | (B(d, 2, 8) << 2));
  // ArelLat = byte3bits1-5(高) | byte4bits5-8(低)，9 位
  o.are_lat = kArelLatMin + kArelRes *
    static_cast<std::uint32_t>((B(d, 2, 1) << 4) | (B(d, 2, 2) << 5) | (B(d, 2, 3) << 6) |
                               (B(d, 2, 4) << 7) | (B(d, 2, 5) << 8) | (B(d, 3, 5) << 0) |
                               (B(d, 3, 6) << 1) | (B(d, 3, 7) << 2) | (B(d, 3, 8) << 3));
}

// 原厂 radarparser.cpp:328-334（0x60E Object Cluster Region）
void Ars408Decoder::handle_region(const std::uint8_t * d)
{
  Ars408Object & o = objects_[d[0]];
  o.obstacle_id = d[0];
  o.coll_det_region_bitfield = d[1];
}

}  // namespace eqm5_ars408
