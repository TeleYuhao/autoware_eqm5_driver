// 导远 INS570D BDDB0B 协议解析实现。字段偏移与缩放逐项对照
// asensing_ros_driver/INS5711DAA_BDDB0B.md 协议表与 ROS1 参考实现 main.cpp。

#include "eqm5_ins570d/ins570d_protocol.h"

#include <cmath>

namespace ins570d
{

namespace
{

// 小端读取辅助：先出现的字节是低位。
inline int16_t rd_i16(const uint8_t * p)
{
  return static_cast<int16_t>(
    static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

inline int32_t rd_i32(const uint8_t * p)
{
  return static_cast<int32_t>(
    static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
    (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
}

inline uint32_t rd_u32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline int64_t rd_i64(const uint8_t * p)
{
  uint64_t v = 0;
  for (int i = 7; i >= 0; --i) {
    v = (v << 8) | static_cast<uint64_t>(p[i]);
  }
  return static_cast<int64_t>(v);
}

}  // namespace

Parser::Parser(double gravity) : gravity_(gravity), xor_fail_count_(0) {}

bool Parser::xor_ok_(const uint8_t * f, std::size_t frame_length) const
{
  uint8_t x = 0;
  for (std::size_t i = 0; i + 1 < frame_length; ++i) {
    x ^= f[i];
  }
  return x == f[frame_length - 1];
}

std::size_t Parser::feed(const uint8_t * data, std::size_t n, std::vector<InsFrame> & out)
{
  if (n > 0) {
    buf_.insert(buf_.end(), data, data + n);
  }
  std::size_t produced = 0;

  while (true) {
    // 丢掉第一个 0xBD 之前的无效字节（参考实现 main.cpp:188-200）
    std::size_t start = 0;
    while (start < buf_.size() && buf_[start] != kSync0) {
      ++start;
    }
    if (start > 0) {
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(start));
    }
    if (buf_.size() < 3) {
      break;
    }
    // 严格连续帧头校验 BD DB 0B（参考实现 main.cpp:209-215）
    if (buf_[1] != kSync1 || buf_[2] != kSync2) {
      buf_.erase(buf_.begin());
      continue;
    }
    if (buf_.size() < kFrameLen63) {
      break;  // 至少 63 字节才能开始校验
    }

    std::size_t frame_length = 0;
    if (buf_.size() >= kFrameLen88) {
      // 缓冲充足：先试 88 再试 63（参考实现 main.cpp:233-249）
      if (xor_ok_(buf_.data(), kFrameLen88)) {
        frame_length = kFrameLen88;
      } else if (xor_ok_(buf_.data(), kFrameLen63)) {
        frame_length = kFrameLen63;
      } else {
        ++xor_fail_count_;
        buf_.erase(buf_.begin());
        continue;
      }
    } else {
      // 缓冲在 [63,88)：等待凑满 88 再判定（见头文件注释：立即判 63 会把
      // 按协议表填局部校验位的未收全 88 帧误判成 63 帧）。
      break;
    }

    InsFrame frame;
    decode_(buf_.data(), frame_length, frame);
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(frame_length));

    // 毒帧门（L1 值域 + L2 连续性）：XOR 通过不代表内容可信——链路字节损伤
    // 产生的 0x00 塌缩帧同样通过整帧异或（2026-11-04 实车抓包实证，见头文件
    // RejectReason 注释与 selftest T10~T13）。拒帧不产出、不与 xor_fail 混计。
    if (gate_(frame)) {
      out.push_back(frame);
      ++produced;
    }
  }
  return produced;
}

std::size_t Parser::flush(std::vector<InsFrame> & out)
{
  std::size_t produced = 0;
  while (buf_.size() >= kFrameLen63) {
    std::size_t frame_length = 0;
    if (buf_.size() >= kFrameLen88 && xor_ok_(buf_.data(), kFrameLen88)) {
      frame_length = kFrameLen88;
    } else if (xor_ok_(buf_.data(), kFrameLen63)) {
      frame_length = kFrameLen63;
    } else {
      break;  // 残留为垃圾/损坏帧，不再推进
    }
    InsFrame frame;
    decode_(buf_.data(), frame_length, frame);
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(frame_length));
    if (gate_(frame)) {  // 尾部毒帧同样拦截（门与 feed 一致，含连续性参考帧）
      out.push_back(frame);
      ++produced;
    }
  }
  return produced;
}

void Parser::decode_(const uint8_t * f, std::size_t frame_length, InsFrame & o) const
{
  o.frame_length = frame_length;

  // ---- 姿态 offset 3~8：raw * 360/32768，deg。先转 double 再做符号运算，
  //      避免 INT16_MIN 取反溢出的 UB（参考实现 main.cpp:270-288 同样处理）。
  o.roll_deg = static_cast<double>(rd_i16(f + 3)) * (360.0 / 32768.0);
  o.pitch_deg = static_cast<double>(rd_i16(f + 5)) * (360.0 / 32768.0);
  o.yaw_deg = static_cast<double>(rd_i16(f + 7)) * (360.0 / 32768.0);

  // ---- 角速度 offset 9~14：raw * 300/32768，deg/s
  o.gyro_x_dps = static_cast<double>(rd_i16(f + 9)) * (300.0 / 32768.0);
  o.gyro_y_dps = static_cast<double>(rd_i16(f + 11)) * (300.0 / 32768.0);
  o.gyro_z_dps = static_cast<double>(rd_i16(f + 13)) * (300.0 / 32768.0);

  // ---- 含重力加速度 offset 15~20：raw * 12/32768 * gravity，m/s^2
  o.accel_x_mps2 = static_cast<double>(rd_i16(f + 15)) * (12.0 / 32768.0) * gravity_;
  o.accel_y_mps2 = static_cast<double>(rd_i16(f + 17)) * (12.0 / 32768.0) * gravity_;
  o.accel_z_mps2 = static_cast<double>(rd_i16(f + 19)) * (12.0 / 32768.0) * gravity_;

  // ---- 标准精度 GNSS 位置 offset 21~32
  o.latitude_deg = static_cast<double>(rd_i32(f + 21)) * 1e-7;
  o.longitude_deg = static_cast<double>(rd_i32(f + 25)) * 1e-7;
  o.altitude_m = static_cast<double>(rd_i32(f + 29)) * 1e-3;

  // ---- NED 速度 offset 33~38：raw * 100/32768，m/s
  o.vel_north_mps = static_cast<double>(rd_i16(f + 33)) * (100.0 / 32768.0);
  o.vel_east_mps = static_cast<double>(rd_i16(f + 35)) * (100.0 / 32768.0);
  o.vel_down_mps = static_cast<double>(rd_i16(f + 37)) * (100.0 / 32768.0);

  // ---- INS 状态 offset 39
  o.ins_status = f[39];
  o.pos_initialized = (o.ins_status & 0x01) != 0;
  o.vel_initialized = (o.ins_status & 0x02) != 0;
  o.att_initialized = (o.ins_status & 0x04) != 0;
  o.heading_initialized = (o.ins_status & 0x08) != 0;

  // ---- 轮询字段 offset 46~51 + 56
  o.poll_type = f[56];
  o.poll_data1 = rd_i16(f + 46);
  o.poll_data2 = rd_i16(f + 48);
  o.poll_data3 = rd_i16(f + 50);
  switch (o.poll_type) {
    case 0:  // 定位精度：exp(Data/100)，m
      o.lat_std_m = std::exp(static_cast<double>(o.poll_data1) / 100.0);
      o.lon_std_m = std::exp(static_cast<double>(o.poll_data2) / 100.0);
      o.alt_std_m = std::exp(static_cast<double>(o.poll_data3) / 100.0);
      break;
    case 1:  // 测速精度：exp(Data/100)，m/s
      o.north_vel_std_mps = std::exp(static_cast<double>(o.poll_data1) / 100.0);
      o.east_vel_std_mps = std::exp(static_cast<double>(o.poll_data2) / 100.0);
      o.ground_vel_std_mps = std::exp(static_cast<double>(o.poll_data3) / 100.0);
      break;
    case 2:  // 姿态精度：exp(Data/100)，deg
      o.roll_std_deg = std::exp(static_cast<double>(o.poll_data1) / 100.0);
      o.pitch_std_deg = std::exp(static_cast<double>(o.poll_data2) / 100.0);
      o.yaw_std_deg = std::exp(static_cast<double>(o.poll_data3) / 100.0);
      break;
    case 22:  // 内部温度：Data1 * 200/32768，℃
      o.temperature_c = static_cast<double>(o.poll_data1) * (200.0 / 32768.0);
      break;
    case 32:  // GPS 状态：Data1 差分定位状态 / Data2 收星数 / Data3 差分定向状态
      o.diff_pos_status = o.poll_data1;
      o.satellite_count = o.poll_data2;
      o.diff_heading_status = o.poll_data3;
      break;
    case 33:  // 轮速状态：Data2 非 0 表示有轮速
      o.wheel_speed_available = o.poll_data2 != 0;
      break;
    default:
      break;
  }

  // ---- GPS 时间 offset 52~55（ms）、58~61（周）----
  o.gps_tow_ms = rd_u32(f + 52);
  o.gps_week = rd_u32(f + 58);

  // ---- 88 字节帧扩展：高精度位置 + 去重力加速度 ----
  if (frame_length == kFrameLen88) {
    o.high_precision_valid = true;
    o.hp_latitude_deg = static_cast<double>(rd_i64(f + 63)) * 1e-8;
    o.hp_longitude_deg = static_cast<double>(rd_i64(f + 71)) * 1e-8;
    o.accel_ng_x_mps2 = static_cast<double>(rd_i16(f + 80)) * (12.0 / 32768.0) * gravity_;
    o.accel_ng_y_mps2 = static_cast<double>(rd_i16(f + 82)) * (12.0 / 32768.0) * gravity_;
    o.accel_ng_z_mps2 = static_cast<double>(rd_i16(f + 84)) * (12.0 / 32768.0) * gravity_;
  }
}

void Parser::decode_raw(const uint8_t * data, std::size_t len, InsFrame & out) const
{
  decode_(data, len, out);
}

RejectReason Parser::range_ok_(const InsFrame & f) const
{
  // 只有 i32/i64/u32 字段能爆表（姿态/角速度/加速度/速度是 i16 缩放，数值
  // 天然有界），逐项卡界；阈值依据见头文件常量注释。
  if (f.gps_week < kWeekMin || f.gps_week > kWeekMax) {
    return RejectReason::kWeekRange;
  }
  if (std::fabs(f.latitude_deg) > kLatMaxDeg || std::fabs(f.longitude_deg) > kLonMaxDeg) {
    return RejectReason::kPosRange;
  }
  if (std::fabs(f.altitude_m) > kAltMaxM) {
    return RejectReason::kAltRange;
  }
  if (f.frame_length == kFrameLen88) {
    if (std::fabs(f.hp_latitude_deg) > kLatMaxDeg || std::fabs(f.hp_longitude_deg) > kLonMaxDeg) {
      return RejectReason::kHpRange;
    }
  }
  return RejectReason::kNone;
}

RejectReason Parser::continuity_ok_(const InsFrame & f) const
{
  const InsFrame & p = last_accepted_;

  // 流断开（串口重连/设备重启，tow 差超 30s）：跳过连续性检查，接受后参考帧
  // 随接受流程自然重定向。
  const int64_t ns_now = gps_week_tow_to_unix_nanos(f.gps_week, f.gps_tow_seconds());
  const int64_t ns_prev = gps_week_tow_to_unix_nanos(p.gps_week, p.gps_tow_seconds());
  if (ns_now > ns_prev ? ns_now - ns_prev > kStreamGapNanos : ns_prev - ns_now > kStreamGapNanos) {
    return RejectReason::kNone;
  }

  // 标准位置：等距柱状近似即可（10ms 帧距下判断百米量级跳变不需要椭球精度）。
  const double cos_lat = std::cos(p.latitude_deg * kDeg2Rad);
  const double d_n = (f.latitude_deg - p.latitude_deg) * 111320.0;
  const double d_e = (f.longitude_deg - p.longitude_deg) * 111320.0 * cos_lat;
  if (std::sqrt(d_n * d_n + d_e * d_e) > kPosJumpMaxM) {
    return RejectReason::kPosJump;
  }
  if (std::fabs(f.altitude_m - p.altitude_m) > kAltJumpMaxM) {
    return RejectReason::kAltJump;
  }
  if (
    std::fabs(f.vel_north_mps - p.vel_north_mps) > kVelJumpMaxMps ||
    std::fabs(f.vel_east_mps - p.vel_east_mps) > kVelJumpMaxMps ||
    std::fabs(f.vel_down_mps - p.vel_down_mps) > kVelJumpMaxMps) {
    return RejectReason::kVelJump;
  }
  // 航向：wrap 后比角差（上电重初始化的一帧大跳会被拒一次，随后自愈）。
  if (std::fabs(wrap_pi((f.yaw_deg - p.yaw_deg) * kDeg2Rad)) > kYawJumpMaxDeg * kDeg2Rad) {
    return RejectReason::kYawJump;
  }
  // 高精度位置：仅相邻两帧均为 88B 时可比（63B 帧该字段是默认 0）。
  if (f.frame_length == kFrameLen88 && p.frame_length == kFrameLen88) {
    const double cos_hp_lat = std::cos(p.hp_latitude_deg * kDeg2Rad);
    const double d_hn = (f.hp_latitude_deg - p.hp_latitude_deg) * 111320.0;
    const double d_he = (f.hp_longitude_deg - p.hp_longitude_deg) * 111320.0 * cos_hp_lat;
    if (std::sqrt(d_hn * d_hn + d_he * d_he) > kPosJumpMaxM) {
      return RejectReason::kHpJump;
    }
  }
  return RejectReason::kNone;
}

bool Parser::gate_(const InsFrame & frame)
{
  RejectReason reject = range_ok_(frame);
  if (reject == RejectReason::kNone && continuity_armed_) {
    reject = continuity_ok_(frame);
  }
  if (reject != RejectReason::kNone) {
    ++implausible_count_;
    last_reject_reason_ = reject;
    continuity_armed_ = false;  // 解除武装：下一帧无条件接受（自愈，防级联拒帧）
    return false;
  }
  last_accepted_ = frame;
  continuity_armed_ = true;
  return true;
}

}  // namespace ins570d
