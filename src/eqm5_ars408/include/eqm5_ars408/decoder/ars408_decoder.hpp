// Copyright 2026 EQM5 driver development
//
// Continental ARS408 目标列表解码器（纯函数状态机，零 ROS 依赖）。
//
// 逐位语义 1:1 转写自实车用过的万集 ROS1 驱动
// drivers/radar_20231117/radar/radar_driver/src/radarparser.cpp:
//   - 帧集：base+0xA(目标数量，一周期结束) +0xB(通用) +0xC(质量) +0xD(扩展) +0xE(区域位域)
//     base = id_base 参数（0x600 或 0x610；原厂三段重复代码 = 三颗雷达各绑一个 base，
//     本移植用参数统一）。前向块原厂同时收 0x60x/0x61x，本移植按 id_base 显式选择。
//   - 位序：原厂 Byte.bit1=LSB（data.h 位域，小端平台），本文件 B(d,byte,bit) 同义。
//   - 数值：常量与原厂 const_vars.h 一致（0.2m/-500m、0.25m/s/-128、RCS 0.5/-64 等）。
//   - 发布时机：收到数量帧(+0xA)时返回 true = 一个量测周期完成，发布的是上一周期
//     累积的目标（原厂语义，一周期滞后），发布后由节点调用 clear_update_flags()。
// 已知与原厂（万集 radarparser.cpp）的刻意差异（2026-10-15 依据 GSML_github/
// radar_ros + GSML_github/ars_40X（大陆官方协议的开源实现）交叉校验修正）：
//   - 0x60C meas_state：原厂嵌套位选择误读保留位（byte7 bits1-2），值 3（预测）/
//     5（合并新建）会被错报成 2/4；已改为官方三位域 byte7 bits3-5；
//   - 0x60C dis_lat_rms / vrel_lat_rms / are_long_rms / orientation_angle_rms 与
//     0x60D are_long / are_lat：原厂跨字节拼接的高位字节错位到相邻信号的字节
//     （与 Class/朝向等字段重叠）；已按 ars_40X object_2_quality / object_3_extended
//     位域修正。0x60B 全部字段、0x60C 的 dis_long_rms/vrel_long_rms/are_lat_rms/
//     prob_of_exist、0x60D 的分类/朝向/长宽均与三方逐位一致，未改动。
//   - 标定参数（DeltaX/Y/Angle）在原厂 2023 版从未被使用，本移植直接不含。

#ifndef EQM5_ARS408__DECODER__ARS408_DECODER_HPP_
#define EQM5_ARS408__DECODER__ARS408_DECODER_HPP_

#include <array>
#include <cstdint>

namespace eqm5_ars408
{

// 原厂 ARSRecData（radarparser.h:122-150）字段逐一对应；rms 保持原厂的档位索引（0-31）
struct Ars408Object
{
  std::uint8_t obstacle_id = 0;
  float longitude_dist = 0.F;  // m，纵向（车前为正）
  float lateral_dist = 0.F;    // m，横向
  float longitude_vel = 0.F;   // m/s 纵向相对速度
  float lateral_vel = 0.F;     // m/s 横向相对速度
  float rcs = 0.F;             // dBm²
  float orientation_angle = 0.F;  // deg
  float length = 0.F;             // m
  float width = 0.F;              // m
  std::uint8_t obstacle_class = 0;   // 0点/1车/2卡车/3人/4摩托/5自行车/6宽/7保留
  std::uint8_t meas_state = 0;
  std::uint8_t dyn_prop = 0;
  std::uint8_t dis_long_rms = 0;
  std::uint8_t dis_lat_rms = 0;
  std::uint8_t vrel_long_rms = 0;
  std::uint8_t vrel_lat_rms = 0;
  std::uint8_t are_lat_rms = 0;
  std::uint8_t are_long_rms = 0;
  std::uint8_t orientation_angle_rms = 0;
  float are_long = 0.F;  // m/s²
  float are_lat = 0.F;
  std::uint8_t prob_of_exist = 0;
  std::uint8_t coll_det_region_bitfield = 0;
  bool is_update = false;
};

class Ars408Decoder
{
public:
  static constexpr std::size_t kMaxObjects = 256;  // 原厂 MaxTarNum

  // id_base: 0x600 或 0x610（同总线两颗 ARS408 时的地址基）
  explicit Ars408Decoder(std::uint32_t id_base = 0x600);

  // 喂一条经典数据帧。返回 true = 数量帧到达，一个周期完成（可发布快照）。
  bool decode(std::uint32_t can_id, const std::uint8_t * data);

  const std::array<Ars408Object, kMaxObjects> & objects() const { return objects_; }
  std::uint8_t nof_objects() const { return nof_objects_; }

  // 发布后清更新标记（原厂 radardriver.cpp:231-234 在发布后全量清零）
  void clear_update_flags();

private:
  bool handle_count(const std::uint8_t * d);      // +0xA
  void handle_general(const std::uint8_t * d);    // +0xB
  void handle_quality(const std::uint8_t * d);    // +0xC
  void handle_extended(const std::uint8_t * d);   // +0xD
  void handle_region(const std::uint8_t * d);     // +0xE

  std::uint32_t id_base_;
  std::array<Ars408Object, kMaxObjects> objects_{};
  std::uint8_t nof_objects_ = 0;
};

}  // namespace eqm5_ars408

#endif  // EQM5_ARS408__DECODER__ARS408_DECODER_HPP_
