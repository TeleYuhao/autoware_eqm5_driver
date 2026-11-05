// Copyright 2026 EQM5 项目
//
// 导远 INS570D BDDB0B 二进制协议解析核心（无 ROS 依赖，纯 C++17 / GCC9 子集）。
//
// 协议要点（与 asensing_ros_driver ROS1 参考实现、INS5711DAA_BDDB0B.md 协议表逐字段核对）：
//   - 帧头 3 字节：0xBD 0xDB 0x0B；小端；整帧 XOR 校验（末字节 = 前 N-1 字节异或）。
//   - 两种帧长：63 字节（截断到 offset 62）、88 字节（全字段 + 高精度位置 + 去重力加速度）。
//   - 字段缩放：姿态 360/32768 deg/LSB，角速度 300/32768 (deg/s)/LSB，
//     加速度 (12/32768) G/LSB（乘本地重力得 m/s^2），经纬度 1e-7 deg/LSB（高精度 1e-8），
//     高度 1e-3 m/LSB，速度 100/32768 (m/s)/LSB，GPS 周内秒 0.00025 s/LSB。
//   - 设备轴系：X 前、Y 右、Z 下（NED 航向，北偏东顺时针为正）。
//     ROS FLU / ENU 转换约定见 to_flu_rpy() 注释。

#ifndef EQM5_INS570D__INS570D_PROTOCOL_H_
#define EQM5_INS570D__INS570D_PROTOCOL_H_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ins570d
{

constexpr uint8_t kSync0 = 0xBD;
constexpr uint8_t kSync1 = 0xDB;
constexpr uint8_t kSync2 = 0x0B;
constexpr std::size_t kFrameLen63 = 63;
constexpr std::size_t kFrameLen88 = 88;

// 参考实现 gravity_acceleration 默认值（asensing_ros_driver/src/main.cpp:110），
// 用于把协议的 G 单位加速度转成 m/s^2。
constexpr double kDefaultGravity = 9.7883105;

inline constexpr double kDeg2Rad = 0.017453292519943295;  // pi/180
inline constexpr double kRad2Deg = 57.29577951308232;   // 180/pi
inline constexpr double kPi = 3.14159265358979323846;

// 解析出的完整帧（物理量，协议原始符号约定：X 前 Y 右 Z 下 / NED）。
struct InsFrame
{
  std::size_t frame_length = 0;  // 实际帧长：63 或 88

  // ---- 姿态（deg，协议符号；FLU/ENU 发布时的取反约定见 to_flu_rpy）----
  double roll_deg = 0.0;   // offset 3
  double pitch_deg = 0.0;  // offset 5（FLU 发布需取反）
  double yaw_deg = 0.0;    // offset 7（NED 航向，北偏东顺时针为正）

  // ---- 角速度（deg/s，协议轴系 X/Y/Z）----
  double gyro_x_dps = 0.0;  // offset 9
  double gyro_y_dps = 0.0;  // offset 11
  double gyro_z_dps = 0.0;  // offset 13

  // ---- 含重力线加速度（m/s^2 = raw * 12/32768 * gravity，协议轴系）----
  double accel_x_mps2 = 0.0;  // offset 15
  double accel_y_mps2 = 0.0;  // offset 17
  double accel_z_mps2 = 0.0;  // offset 19

  // ---- 标准精度 GNSS 位置 ----
  double latitude_deg = 0.0;   // offset 21，raw * 1e-7
  double longitude_deg = 0.0;  // offset 25，raw * 1e-7
  double altitude_m = 0.0;     // offset 29，raw * 1e-3

  // ---- 速度（m/s，NED；offset 37 协议名为地对天向速度，向下为正）----
  double vel_north_mps = 0.0;  // offset 33
  double vel_east_mps = 0.0;   // offset 35
  double vel_down_mps = 0.0;   // offset 37

  // ---- INS 初始化状态（offset 39，位掩码）----
  uint8_t ins_status = 0;
  bool pos_initialized = false;      // bit0 0x01
  bool vel_initialized = false;      // bit1 0x02
  bool att_initialized = false;      // bit2 0x04
  bool heading_initialized = false;  // bit3 0x08

  // ---- 轮询字段（offset 46~51 数据 + offset 56 类型，时分复用）----
  uint8_t poll_type = 0;
  int16_t poll_data1 = 0;  // 原始 I16
  int16_t poll_data2 = 0;
  int16_t poll_data3 = 0;
  // 以下为按 poll_type 解释后的值，仅对应类型的字段有意义（其余保持默认）：
  double lat_std_m = 0.0;              // type 0: exp(Data1/100)
  double lon_std_m = 0.0;              // type 0
  double alt_std_m = 0.0;              // type 0
  double north_vel_std_mps = 0.0;      // type 1
  double east_vel_std_mps = 0.0;       // type 1
  double ground_vel_std_mps = 0.0;     // type 1
  double roll_std_deg = 0.0;           // type 2
  double pitch_std_deg = 0.0;          // type 2
  double yaw_std_deg = 0.0;            // type 2
  double temperature_c = 0.0;          // type 22: Data1 * 200/32768
  int diff_pos_status = -1;            // type 32: Data1（48/49/50 为固定解高档）
  int satellite_count = -1;            // type 32: Data2
  int diff_heading_status = -1;        // type 32: Data3
  bool wheel_speed_available = false;  // type 33: Data2 != 0

  // ---- GPS 时间（帧内时间；默认用它打 header.stamp，见 gps_week_tow_to_unix_nanos）----
  uint32_t gps_tow_ms = 0;  // offset 52，周内 0.25ms tick（字段名沿用参考实现，LSB=0.00025s）
  uint32_t gps_week = 0;    // offset 58

  // ---- 88 字节帧扩展字段（63 字节帧保持默认）----
  bool high_precision_valid = false;  // 本帧为 88 字节帧时为 true
  double hp_latitude_deg = 0.0;       // offset 63，raw * 1e-8（毫米级）
  double hp_longitude_deg = 0.0;      // offset 71，raw * 1e-8
  double accel_ng_x_mps2 = 0.0;       // offset 80，去重力加速度 m/s^2（协议轴系）
  double accel_ng_y_mps2 = 0.0;       // offset 82
  double accel_ng_z_mps2 = 0.0;       // offset 84

  // GPS 时间是否可信（参考实现 main.cpp:393 的判定）。
  bool gps_time_valid() const { return gps_week > 2400 && gps_tow_ms > 0; }
  // GPS 周内秒（s）= raw * 0.00025。
  double gps_tow_seconds() const { return static_cast<double>(gps_tow_ms) * 0.00025; }
};

// ---- 合理性门（2026-11 实车毒帧回归，见 selftest T10~T13 与 .scratch/ins-poison-frames）----
// 串口链路偶发字节损伤会产生"整帧 XOR 仍通过"的毒帧（塌缩/插入的字节恰为 0x00，
// 不参与异或）。真实案例曾发布 alt=1,493,235m、hp 纬度=-21.6 亿 deg、week=327793
// （打穿授时步进把主机钟带飞 ~6300 年）。门分两层：
//   L1 值域门：i16 缩放字段（姿态/角速度/加速度/速度）数值天然有界不可能爆表，
//     只有 i32/i64/u32 字段（位置/高度/GPS 时间）能异常，逐一卡界；
//   L2 连续性门：10ms 帧间隔下单帧跳变物理不可能（所列阈值对应数百 g 量级），
//     用上一 accepted 帧做参考；tow 差超 30s 视为流断开，跳过检查并重定向参考帧；
//     拒帧后解除武装，下一帧无条件接受（自愈，避免级联拒帧）。
// 门失败帧不产出、不计数到 xor_fail（那是校验层），单独计 implausible。
constexpr uint32_t kWeekMin = 2400;  // 2025-10 前的周数正常流不会出现（冷启动 week=0 也拦）
constexpr uint32_t kWeekMax = 4000;  // ~2076 年，防损伤周数（实测毒帧 327793 / 4.26e9）
constexpr double kLatMaxDeg = 90.0;
constexpr double kLonMaxDeg = 180.0;
constexpr double kAltMaxM = 10000.0;         // |alt|≤此值放行（边界值含 10000.0）；实测毒帧 1.49e6 m
constexpr double kPosJumpMaxM = 100.0;       // 10ms 内 100m = 36000 km/h
constexpr double kAltJumpMaxM = 10.0;        // 10ms 内 10m = 1000 m/s 垂直速度
constexpr double kVelJumpMaxMps = 20.0;      // 10ms 内 20m/s = ~200 g
constexpr double kYawJumpMaxDeg = 30.0;      // 10ms 内 30° = 3000°/s，陀螺满量程 300°/s
// 流断开豁免阈值：短于 30s 的串口中断期间车辆物理运动仍连续（10m/s × 30s =
// 300m，超 L2 位置界则最多拒恢复后首帧并自愈），连续性检查始终执行；超过
// 30s（重连/设备重启）才豁免一次。 tow 单帧毒化（≤30s 级跳变）因此同样被
// 值域连续性覆盖。
constexpr int64_t kStreamGapNanos = 30000000000LL;

// 拒帧原因（诊断可见性：链路统计/日志/selftest 断言用）。
enum class RejectReason
{
  kNone = 0,
  kWeekRange,  // L1: GPS 周数越界
  kPosRange,   // L1: 经纬度越界
  kAltRange,   // L1: 高度越界
  kHpRange,    // L1: 88B 帧高精度经纬度越界
  kPosJump,    // L2: 标准位置单帧跳变超限
  kHpJump,     // L2: 高精度位置单帧跳变超限（仅相邻两帧均 88B 时检查）
  kAltJump,    // L2: 高度单帧跳变超限
  kVelJump,    // L2: 速度单帧跳变超限
  kYawJump,    // L2: 航向单帧跳变超限（wrap 后）
};

// RejectReason 的短名（链路统计/日志用，"none" 表示无拒绝）。
inline const char * reject_reason_name(RejectReason r)
{
  switch (r) {
    case RejectReason::kWeekRange: return "week_range";
    case RejectReason::kPosRange: return "pos_range";
    case RejectReason::kAltRange: return "alt_range";
    case RejectReason::kHpRange: return "hp_range";
    case RejectReason::kPosJump: return "pos_jump";
    case RejectReason::kHpJump: return "hp_jump";
    case RejectReason::kAltJump: return "alt_jump";
    case RejectReason::kVelJump: return "vel_jump";
    case RejectReason::kYawJump: return "yaw_jump";
    case RejectReason::kNone: break;
  }
  return "none";
}

// FLU 姿态（rad，REP-103：x 前 y 左 z 上；yaw 为 ENU 航向，东偏北逆时针为正）。
struct FluRpy
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

// 四元数（w 在前，与 geometry_msgs/Quaternion 字段布局一致）。
struct Quaternion
{
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// ENU 系速度（m/s）。
struct EnuVelocity
{
  double x = 0.0;  // 东向
  double y = 0.0;  // 北向
  double z = 0.0;  // 天向
};

// 角度归一化到 (-pi, pi]。
inline double wrap_pi(double angle)
{
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle <= -kPi) angle += 2.0 * kPi;
  return angle;
}

// 设备姿态（deg，X 前 Y 右 Z 下 / NED）-> FLU 姿态（rad，z 轴朝上）。
// 取反约定照抄 ROS1 参考实现 asensing_ros_driver/src/main.cpp:282-288：
//   roll  不取反；
//   pitch 取反 —— 设备 Y 轴朝右，FLU 的 Y 轴朝左，绕相反轴旋转角变号；
//   yaw   取反后再加 90° —— 设备航向 NED（北偏东、顺时针为正），FLU 的 z 轴朝上、
//         ENU 航向（东偏北、逆时针为正），故 yaw_flu = wrap(90° - yaw_ned)。
inline FluRpy to_flu_rpy(const InsFrame & f)
{
  FluRpy r;
  r.roll = f.roll_deg * kDeg2Rad;
  r.pitch = -f.pitch_deg * kDeg2Rad;
  r.yaw = wrap_pi(kPi / 2.0 - f.yaw_deg * kDeg2Rad);
  return r;
}

// FLU 欧拉角（ZYX 内旋约定）-> 四元数，公式与参考实现 main.cpp:605-617 逐项一致。
inline Quaternion rpy_to_quaternion(const FluRpy & r)
{
  const double cr = std::cos(r.roll * 0.5), sr = std::sin(r.roll * 0.5);
  const double cp = std::cos(r.pitch * 0.5), sp = std::sin(r.pitch * 0.5);
  const double cy = std::cos(r.yaw * 0.5), sy = std::sin(r.yaw * 0.5);
  Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

// NED 速度 -> ENU 速度：x=东向、y=北向、z=天向（地对天向速度向下为正，故 z 取反）。
inline EnuVelocity ned_to_enu(double north_mps, double east_mps, double down_mps)
{
  EnuVelocity v;
  v.x = east_mps;
  v.y = north_mps;
  v.z = -down_mps;
  return v;
}

// GPS 周 + 周内秒 -> Unix 纪元纳秒（UTC）。
// GPS 纪元 = 1980-01-06 00:00:00 UTC = Unix 315964800；GPS 领先 UTC 18s（当前
// 跳秒，上次调整 2017-01-01），设备时间不含跳秒故固定扣 18。
inline int64_t gps_week_tow_to_unix_nanos(uint32_t gps_week, double tow_seconds)
{
  constexpr int64_t kGpsEpochUnixNanos = 315964800LL * 1000000000LL;
  constexpr int64_t kGpsUtcLeapNanos = 18LL * 1000000000LL;
  const int64_t week_nanos = static_cast<int64_t>(gps_week) * 604800LL * 1000000000LL;
  return kGpsEpochUnixNanos + week_nanos +
         static_cast<int64_t>(std::llround(tow_seconds * 1e9)) - kGpsUtcLeapNanos;
}

// ---- L3 戳跳变守卫（节点层 make_stamp 用；纯函数以便 selftest T14 覆盖）----
// 10ms 帧距下正向跳变超过 2s 的"采样"物理不可能，判定为漏网损伤帧（如周数
// 落在值域门区间内的 tow 前跳毒帧）。不采信即：不打戳、不更新 last_stamp、
// 不触发授时步进（否则主机钟会被带飞，2026-11-04 实车毒帧教训）。
// 负向（时间倒退）由节点保序回退处理，不在此判定；首帧（last_accepted_ns
// == 0）恒放行——授时编排的初始大步进是设计行为。
inline constexpr int64_t kMaxStampJumpNanos = 2000000000LL;  // 2s

inline bool stamp_jump_ok(int64_t ns, int64_t last_accepted_ns)
{
  return last_accepted_ns == 0 || ns - last_accepted_ns <= kMaxStampJumpNanos;
}

// 流式解析器：feed 进原始字节，吐出校验通过的完整帧。
// 同步 / 判长算法基于参考实现 main.cpp:186-262，有一处刻意差异：
//   搜 0xBD -> 校验 BD DB 0B -> 缓冲 >= 88 时先试 88 再试 63 的整帧 XOR；
//   帧头匹配但两种长度 XOR 均失败 -> 跳 1 字节重新同步；
//   缓冲在 [63,88) 时【等待凑满 88 再判定】，而不是像参考实现那样立即判 63。
// 差异原因：协议表（INS5711DAA_BDDB0B.md 偏移 62"局部校验位 = XOR(0~61)"）如果
// 属实，未收全的 88 帧前 63 字节必然通过 63B 整帧校验，参考实现会把它误判成
// 63B 帧；等待策略对两种实机行为都正确，代价是 63B 帧多缓冲 <=25 字节
// （115200 波特下约 2ms）。连续数据流下无影响；抓包/测试的流尾部用 flush() 兜底。
class Parser
{
public:
  explicit Parser(double gravity = kDefaultGravity);

  // 送入串口新读到的字节，解析出的完整帧追加到 out，返回本次新增帧数。
  std::size_t feed(const uint8_t * data, std::size_t n, std::vector<InsFrame> & out);

  // 流结束（抓包尾部/单帧测试）时调用：对残留缓冲做最后一次 63/88 判定。
  std::size_t flush(std::vector<InsFrame> & out);

  // 帧头匹配但整帧 XOR 校验失败的次数（串口质量诊断用）。
  std::size_t xor_fail_count() const { return xor_fail_count_; }
  // 值域/连续性门拒绝的帧数（链路损伤毒帧，见 RejectReason 注释）。
  std::size_t implausible_count() const { return implausible_count_; }
  // 最近一次拒帧原因（implausible_count 增长时读它定位是哪道门）。
  RejectReason last_reject_reason() const { return last_reject_reason_; }
  // 当前缓冲字节数（未凑满一帧的尾部）。
  std::size_t buffered_bytes() const { return buf_.size(); }

  // 仅解码不做合理性门（selftest 的解码边界覆盖用测试钩子；生产路径一律走
  // feed/flush，不要用它绕过毒帧门）。len 必须 63 或 88。
  void decode_raw(const uint8_t * data, std::size_t len, InsFrame & out) const;

private:
  bool xor_ok_(const uint8_t * f, std::size_t frame_length) const;
  void decode_(const uint8_t * f, std::size_t frame_length, InsFrame & out) const;
  // L1 值域门：位置/高度/GPS 时间逐字段卡界（i16 缩放字段天然有界不需查）。
  RejectReason range_ok_(const InsFrame & f) const;
  // L2 连续性门：与上一 accepted 帧比物理不可能的单帧跳变。
  RejectReason continuity_ok_(const InsFrame & f) const;
  // feed/flush 共用的门入口：过门则更新 L2 参考帧并返回 true（可发布），
  // 拒帧则计数、记录原因、解除武装并返回 false。
  bool gate_(const InsFrame & frame);

  double gravity_;
  std::vector<uint8_t> buf_;
  std::size_t xor_fail_count_;
  std::size_t implausible_count_ = 0;
  RejectReason last_reject_reason_ = RejectReason::kNone;
  InsFrame last_accepted_{};       // L2 参考帧（最近一个通过全部门限的帧）
  bool continuity_armed_ = false;  // 拒帧后解除，下一帧无条件接受并重新武装
};

}  // namespace ins570d

#endif  // EQM5_INS570D__INS570D_PROTOCOL_H_
