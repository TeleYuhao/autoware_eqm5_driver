// eqm5_ins570d：导远 INS570D 组合导航 ROS2 驱动（rclcpp + termios 裸串口）。
//
// 职责划分：协议解析（帧同步/XOR/63/88 判定/全字段解码）全部在无 ROS 依赖的
// ins570d_protocol 里（车机编译前可用 selftest.sh 单独验证）；本文件只做
// 串口 IO 与消息填充。
//
// 发布（话题名为节点相对名，launch 里重映射到车端标准名）：
//   imu_data               sensor_msgs/Imu                        RELIABLE/KEEP_LAST(100)
//     - FLU（REP-103）：姿态四元数、角速度、含重力线加速度（×9.7883105）
//     - QoS 不用 SensorDataQoS 的原因见构造函数处注释（车端畸变校正组件为
//       RELIABLE 订阅，BEST_EFFORT 发布是不兼容对）。
//     - 姿态协方差来自协议轮询 Type=2 的姿态标准差；角速度/线加速度协议无精度
//       字段，协方差按 msg 约定填 -1（无估计）。
//   gnss_fix               sensor_msgs/NavSatFix                  默认 QoS
//     - status 按 Type=32 差分定位状态映射；48/49/50（固定解）视为高精度档，
//       88 字节帧时用 1e-8 度高精度经纬度，否则用 1e-7 标准精度。
//   heading_deg           std_msgs/Float64                     默认 QoS
//     - NED 罗盘航向（北偏东顺时针，[0,360) 度），由 ENU 航向换算（取反约定见下），
//       供上车人工判读航向。注意：autoware_sensing_msgs/GnssInsOrientationStamped
//       发布器为在无 autoware 的 JP5 车机可编译而移除，JP6.2 集成 gnss_poser 时
//       按 README「Autoware 集成」一节加回（约 20 行）。
//   twist                  geometry_msgs/TwistStamped             默认 QoS
//     - NED→ENU 速度（publish_twist 参数开关，默认开）。
//
// 时间戳：默认用帧内协议 GPS 时间（周+周内秒，0.25ms 分辨率）打 header.stamp，
// 消灭串口批读（VTIME=100ms）+处理延迟带来的抖动（主机时间实测 dt std 7.4ms、
// max 165ms）；GPS 时间无效或时间倒退时回退 this->now() 并计数（链路统计可见），
// use_gps_time 参数可关。详见 README「时间戳」一节。
// 授时：sync_host_clock=true 时以 GPS 时间步进校主机钟（阈值
// sync_step_threshold_ms），使雷达/相机等主机时基传感器与 GPS 时基合并；
// 链路统计 gps_host_offset 常年可见两钟偏差。详见 docs/ins570d-授时与时基统一方案.md。

#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <ctime>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float64.hpp>

#include "eqm5_ins570d/ins570d_protocol.h"

namespace eqm5_ins570d
{

using sensor_msgs::msg::Imu;
using sensor_msgs::msg::NavSatFix;
using geometry_msgs::msg::TwistStamped;
using std_msgs::msg::Float64;

class Ins570dNode : public rclcpp::Node
{
public:
  Ins570dNode() : Node("ins570d"), parser_(ins570d::kDefaultGravity)
  {
    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttysWK1");
    baudrate_ = static_cast<int>(declare_parameter<int64_t>("baudrate", 115200));
    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");
    publish_twist_ = declare_parameter<bool>("publish_twist", true);
    use_gps_time_ = declare_parameter<bool>("use_gps_time", true);
    sync_host_clock_ = declare_parameter<bool>("sync_host_clock", false);
    sync_step_threshold_ms_ =
      static_cast<int>(declare_parameter<int64_t>("sync_step_threshold_ms", 200));

    // 注意：刻意不用 SensorDataQoS（BEST_EFFORT）。车端点云畸变校正组件
    // DistortionCorrectorComponent（remap ~/input/imu -> /sensing/imu/imu_data，
    // use_imu:true）实测订阅 QoS 为 RELIABLE/KEEP_LAST(100)（复现命令见 README
    // 「QoS 说明」一节），BEST_EFFORT 发布 x RELIABLE 订阅是 DDS 不兼容对，
    // IMU 数据将完全不流入畸变校正链。RELIABLE 发布对 RELIABLE / BEST_EFFORT
    // 订阅均兼容（发布端可靠性只能被降档消费），故取 RELIABLE。
    imu_pub_ = create_publisher<Imu>("imu_data", rclcpp::QoS(rclcpp::KeepLast(100)).reliable());
    fix_pub_ = create_publisher<NavSatFix>("gnss_fix", 10);
    heading_pub_ = create_publisher<Float64>("heading_deg", 10);
    if (publish_twist_) {
      twist_pub_ = create_publisher<TwistStamped>("twist", 10);
    }

    RCLCPP_INFO(
      get_logger(),
      "INS570D driver: port=%s baud=%d frame_id=%s publish_twist=%d use_gps_time=%d "
      "sync_host_clock=%d sync_threshold=%dms gravity=%.7f "
      "(协议 63B/88B 均支持；两个波特率 115200/230400 均可配)",
      serial_port_.c_str(), baudrate_, frame_id_.c_str(), publish_twist_ ? 1 : 0,
      use_gps_time_ ? 1 : 0, sync_host_clock_ ? 1 : 0, sync_step_threshold_ms_,
      ins570d::kDefaultGravity);
  }

  // 主循环：打开串口 -> 读/解析/发布；出错关闭后指数退避重连（封顶 5s）。
  // 返回值作为进程退出码（0 = 正常 shutdown）。
  int run()
  {
    double backoff_s = 0.5;
    while (rclcpp::ok()) {
      const int fd = open_serial();
      if (fd < 0) {
        RCLCPP_WARN(
          get_logger(), "cannot open %s (%s), retry in %.1fs", serial_port_.c_str(),
          std::strerror(errno), backoff_s);
        sleep_sliced(backoff_s);
        backoff_s = std::min(backoff_s * 2.0, 5.0);
        continue;
      }
      backoff_s = 0.5;
      RCLCPP_INFO(get_logger(), "serial %s opened (baud %d), reading...", serial_port_.c_str(), baudrate_);

      const bool io_error = !process_serial(fd);
      const int saved_errno = errno;  // close 可能覆盖 errno，先存下来
      ::close(fd);
      if (!rclcpp::ok()) {
        break;
      }
      if (io_error) {
        RCLCPP_WARN(get_logger(), "serial %s read error (%s), reconnecting", serial_port_.c_str(), std::strerror(saved_errno));
        sleep_sliced(backoff_s);
        backoff_s = std::min(backoff_s * 2.0, 5.0);
      }
    }
    return 0;
  }

private:
  // ---- 串口（termios 裸写，8N1、无流控、100ms 读超时） ----
  static speed_t baud_to_speed(int baud)
  {
    switch (baud) {
      case 9600: return B9600;
      case 19200: return B19200;
      case 38400: return B38400;
      case 57600: return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      case 460800: return B460800;
      case 921600: return B921600;
      default: return 0;
    }
  }

  int open_serial()
  {
    const speed_t speed = baud_to_speed(baudrate_);
    if (speed == 0) {
      RCLCPP_ERROR(get_logger(), "unsupported baudrate %d", baudrate_);
      std::exit(1);
    }
    const int fd = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY);
    if (fd < 0) {
      return -1;
    }
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
      ::close(fd);
      return -1;
    }
    ::cfmakeraw(&tio);
    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CSTOPB;              // 1 停止位
    tio.c_cflag &= ~PARENB;              // 无校验
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;                  // 8 数据位
    tio.c_cflag &= ~CRTSCTS;             // 无流控
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;                 // 100ms 读超时，保证能检查 shutdown
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
      ::close(fd);
      return -1;
    }
    ::tcflush(fd, TCIOFLUSH);  // 丢弃打开前积压的旧数据，帧同步从新数据开始
    return fd;
  }

  // 返回 false 表示 IO 错误（需要重连）；rclcpp shutdown 时正常返回 true。
  bool process_serial(int fd)
  {
    uint8_t chunk[4096];
    std::vector<ins570d::InsFrame> frames;
    rclcpp::Time t_log_last = now();  // 统计窗口起点，每打一行后复位
    std::size_t frames_since_log = 0;

    while (rclcpp::ok()) {
      const ssize_t n = ::read(fd, chunk, sizeof(chunk));
      if (n < 0) {
        if (errno == EINTR || errno == EAGAIN) {
          continue;
        }
        return false;  // 设备拔出等硬错误 -> 重连
      }
      if (n == 0) {
        continue;  // 100ms 超时，无数据
      }

      parser_.feed(chunk, static_cast<std::size_t>(n), frames);
      for (const auto & f : frames) {
        publish_frame(f);
        ++frames_since_log;
      }
      frames.clear();

      // 毒帧门拦截增量告警（链路损伤的可见性；持续增长说明链路质量劣化）
      if (parser_.implausible_count() != implausible_logged_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "implausible frame rejected (%s), total=%zu — check serial link quality",
          ins570d::reject_reason_name(parser_.last_reject_reason()),
          parser_.implausible_count());
        implausible_logged_ = parser_.implausible_count();
      }

      // 每 5s 输出一次链路统计（明天波特率/帧长确认时直接看这个）
      const rclcpp::Time t_now = now();
      const double window_s = (t_now - t_log_last).seconds();
      if (window_s >= 5.0) {
        RCLCPP_INFO(
          get_logger(), "link: %.1f fps (63B=%zu 88B=%zu total=%zu) xor_fail=%zu "
                        "implausible=%zu(%s) buffered=%zu "
                        "gps_stamp_fallback=%zu stamp_jump_reject=%zu "
                        "gps_host_offset=%+.1fms sync_steps=%zu bad_fix_drop=%zu",
          static_cast<double>(frames_since_log) / window_s, count_63_, count_88_,
          count_total_, parser_.xor_fail_count(), parser_.implausible_count(),
          ins570d::reject_reason_name(parser_.last_reject_reason()),
          parser_.buffered_bytes(), gps_stamp_fallbacks_, stamp_jump_rejects_,
          gps_host_offset_ms_, sync_steps_, bad_fix_drops_);
        frames_since_log = 0;
        t_log_last = t_now;  // 复位窗口，fps 分母始终是本窗口时长
      }
    }
    return true;
  }

  // ---- 时间戳：默认协议 GPS 时间，无效/倒退/毒跳变回退主机时间 ----
  // GPS 时间是采样时刻，直接消灭串口批读与解析延迟的抖动；回退保序（时间戳
  // 严格不倒退），回退次数在链路统计行可见，正常流上应恒为 0。
  // L3 戳跳变守卫（判定逻辑为协议头纯函数 ins570d::stamp_jump_ok，selftest
  // T14 覆盖）：正向跳变超限的采样不采信——不打戳、不更新 last_stamp_nanos_
  // （防后续正常帧永久回退）、不触发授时步进（防主机钟被带飞）。
  rclcpp::Time make_stamp(const ins570d::InsFrame & f)
  {
    if (use_gps_time_ && f.gps_time_valid()) {
      const int64_t ns = ins570d::gps_week_tow_to_unix_nanos(f.gps_week, f.gps_tow_seconds());
      if (!ins570d::stamp_jump_ok(ns, last_stamp_nanos_)) {
        ++stamp_jump_rejects_;
        return now();
      }
      // 主机钟 − GPS 钟（+ = 主机快，与 README/授时文档一致）；GPS 采样时刻
      // 早于本行执行（串口传输+解析），故正常流上略偏正（~8ms @88B/115200）。
      gps_host_offset_ms_ = (now().nanoseconds() - ns) / 1e6;
      maybe_sync_clock(ns);
      if (ns >= last_stamp_nanos_) {
        last_stamp_nanos_ = ns;
        return rclcpp::Time(ns, RCL_SYSTEM_TIME);
      }
      ++gps_stamp_fallbacks_;  // 设备时间倒退（异常流），保序回退
    } else if (use_gps_time_) {
      ++gps_stamp_fallbacks_;  // GPS 时间无效（未定位/冷启动）
    }
    return now();
  }

  // ---- 授时：sync_host_clock=true 时用 GPS 时间校主机钟 ----
  // 步进策略（settimeofday 类一次性跳变，非 slew）：|偏差| 超过阈值才步进，
  // 步进让全系统其余传感器（雷达/相机=主机时间）与 GPS 时基重新合并。
  // 注意：步进瞬间系统时钟跳变，建议车端在 INS 先启、其他传感器未启时完成
  // 首次步进（或步进后重启全部传感器）。需要 CAP_SYS_TIME（root）。
  void maybe_sync_clock(int64_t gps_ns)
  {
    if (!sync_host_clock_) {
      return;
    }
    const int64_t host_ns = now().nanoseconds();
    const int64_t delta_ms = (gps_ns - host_ns) / 1000000;
    if (std::abs(delta_ms) <= sync_step_threshold_ms_) {
      return;
    }
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(gps_ns / 1000000000LL);
    ts.tv_nsec = static_cast<long>(gps_ns % 1000000000LL);
    if (::clock_settime(CLOCK_REALTIME, &ts) == 0) {
      ++sync_steps_;
      RCLCPP_WARN(
        get_logger(), "host clock stepped by %+.3f s to GPS time (sync_steps=%zu)",
        delta_ms / 1000.0, sync_steps_);
    } else {
      RCLCPP_ERROR(
        get_logger(), "clock_settime failed (%s) — disabling sync_host_clock. "
                      "run the node as root (CAP_SYS_TIME) or use chrony instead.",
        std::strerror(errno));
      sync_host_clock_ = false;
    }
  }

  // ---- 消息填充与发布（坐标系约定与 ROS1 参考实现逐项一致） ----
  void publish_frame(const ins570d::InsFrame & f)
  {
    ++count_total_;
    if (f.frame_length == ins570d::kFrameLen88) {
      ++count_88_;
    } else {
      ++count_63_;
    }

    // 轮询字段缓存（每帧只更新一种类型，约 6 帧一个周期 ≈ 40ms @150Hz）
    if (f.poll_type == 0) {
      lat_std_m_ = f.lat_std_m;
      lon_std_m_ = f.lon_std_m;
      alt_std_m_ = f.alt_std_m;
      pos_std_valid_ = true;
    } else if (f.poll_type == 2) {
      roll_std_deg_ = f.roll_std_deg;
      pitch_std_deg_ = f.pitch_std_deg;
      yaw_std_deg_ = f.yaw_std_deg;
      att_std_valid_ = true;
    } else if (f.poll_type == 32) {
      diff_pos_status_ = f.diff_pos_status;
      satellite_count_ = f.satellite_count;
      diff_heading_status_ = f.diff_heading_status;
      type32_ever_ = true;
    }

    const rclcpp::Time stamp = make_stamp(f);

    // ---------- sensor_msgs/Imu（FLU，SensorDataQoS）----------
    // 设备轴系 X前Y右Z下 -> FLU（REP-103 x前y左z上）取反约定（参考实现
    // main.cpp:281-328）：roll 不变；pitch 取反；yaw 取反后 +90°（NED 航向 ->
    // ENU 航向）。gyro/accel 同理 y、z 取反。
    const ins570d::FluRpy flu = ins570d::to_flu_rpy(f);
    const ins570d::Quaternion q = ins570d::rpy_to_quaternion(flu);

    Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = frame_id_;
    imu.orientation.w = q.w;
    imu.orientation.x = q.x;
    imu.orientation.y = q.y;
    imu.orientation.z = q.z;
    imu.angular_velocity.x = f.gyro_x_dps * ins570d::kDeg2Rad;
    imu.angular_velocity.y = -f.gyro_y_dps * ins570d::kDeg2Rad;  // y 取反
    imu.angular_velocity.z = -f.gyro_z_dps * ins570d::kDeg2Rad;  // z 取反
    // 含重力线加速度：协议 (12/32768)G/LSB，已在解析核心乘 9.7883105 转 m/s^2
    imu.linear_acceleration.x = f.accel_x_mps2;
    imu.linear_acceleration.y = -f.accel_y_mps2;  // y 取反
    imu.linear_acceleration.z = -f.accel_z_mps2;  // z 取反
    // 协议没有陀螺/加计精度字段：按 Imu.msg 约定填 -1 表示无该量的估计
    imu.angular_velocity_covariance[0] = -1.0;
    imu.linear_acceleration_covariance[0] = -1.0;
    if (att_std_valid_) {
      const double r = roll_std_deg_ * ins570d::kDeg2Rad;
      const double p = pitch_std_deg_ * ins570d::kDeg2Rad;
      const double y = yaw_std_deg_ * ins570d::kDeg2Rad;
      imu.orientation_covariance[0] = r * r;  // roll
      imu.orientation_covariance[4] = p * p;  // pitch
      imu.orientation_covariance[8] = y * y;  // yaw
    } else {
      imu.orientation_covariance[0] = -1.0;
    }
    imu_pub_->publish(imu);

    // ---------- sensor_msgs/NavSatFix ----------
    NavSatFix fix;
    fix.header.stamp = stamp;
    fix.header.frame_id = frame_id_;
    fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    // status 按差分定位状态映射（参考实现 main.cpp:460-484；未收到 Type=32
    // 前保持 NO_FIX，未知枚举保持上次值）
    if (!type32_ever_ || diff_pos_status_ == 0) {
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    } else if (diff_pos_status_ == 16) {
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    } else if (diff_pos_status_ == 18) {
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX;
    } else if (
      diff_pos_status_ == 17 || diff_pos_status_ == 32 || diff_pos_status_ == 33 ||
      diff_pos_status_ == 34 || diff_pos_status_ == 48 || diff_pos_status_ == 49 ||
      diff_pos_status_ == 50) {
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    } else {
      fix.status.status = last_fix_status_;
    }
    last_fix_status_ = fix.status.status;

    // 48/49/50（L1/宽巷/窄巷固定解）视为高精度档：88 字节帧时用 1e-8 度
    // 高精度经纬度（参考实现 main.cpp:632-641）
    const bool use_hp =
      (diff_pos_status_ == 48 || diff_pos_status_ == 49 || diff_pos_status_ == 50) && type32_ever_;
    if (use_hp && f.high_precision_valid) {
      fix.latitude = f.hp_latitude_deg;
      fix.longitude = f.hp_longitude_deg;
    } else {
      if (use_hp) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "diff status %d asks high precision but frame is 63B, using 1e-7 position",
          diff_pos_status_);
      }
      fix.latitude = f.latitude_deg;
      fix.longitude = f.longitude_deg;
    }
    fix.altitude = f.altitude_m;
    if (pos_std_valid_) {
      fix.position_covariance[0] = lon_std_m_ * lon_std_m_;  // ENU x = 东向
      fix.position_covariance[4] = lat_std_m_ * lat_std_m_;  // ENU y = 北向
      fix.position_covariance[8] = alt_std_m_ * alt_std_m_;  // ENU z = 天向
      fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    } else {
      fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    }
    // 帧合法性守卫（2026-11-03 实车）：串口错位/半帧解析会产生离谱经纬度
    //（实测 lat=8.4e6 度），下游 gnss_poser 收到越界值会直接 abort——丢弃该帧。
    if (std::abs(fix.latitude) > 90.0 || std::abs(fix.longitude) > 180.0) {
      ++bad_fix_drops_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "dropping out-of-range GNSS fix (lat=%.4f lon=%.4f)",
        fix.latitude, fix.longitude);
    } else {
      fix_pub_->publish(fix);
    }

    // ---------- std_msgs/Float64 heading_deg ----------
    // 航向换算：设备/FLU 航向 ENU 化后（flu.yaw，东偏北逆时针为正，取反约定见
    // to_flu_rpy），罗盘航向 = wrap(90° - enu_yaw_deg)（北偏东顺时针）。人工对照
    // 已知方向判读用；Autoware gnss_poser 集成在 JP6.2 阶段加回
    // GnssInsOrientationStamped（见文件头注释）。
    const double compass_deg = std::fmod(std::fmod(90.0 - flu.yaw * ins570d::kRad2Deg, 360.0) + 360.0, 360.0);
    Float64 hdg;
    hdg.data = compass_deg;
    heading_pub_->publish(hdg);

    // ---------- geometry_msgs/TwistStamped（NED→ENU，默认开）----------
    if (publish_twist_) {
      // GNSS 速度是导航系（NED）下的速度：东向->x、北向->y、天向->z（地对天向
      // 速度向下为正故取反）。注意 header.frame_id 只是沿用配置，速度本身并
      // 非 frame_id 刚体系下的速度（见 README 已知限制）。
      const ins570d::EnuVelocity v = ins570d::ned_to_enu(f.vel_north_mps, f.vel_east_mps, f.vel_down_mps);
      TwistStamped twist;
      twist.header.stamp = stamp;
      twist.header.frame_id = frame_id_;
      twist.twist.linear.x = v.x;
      twist.twist.linear.y = v.y;
      twist.twist.linear.z = v.z;
      twist_pub_->publish(twist);
    }
  }

  // 可被 Ctrl-C 打断的休眠（每 100ms 检查一次 shutdown）。
  void sleep_sliced(double seconds)
  {
    const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(seconds));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  // ---- 参数 ----
  std::string serial_port_;
  int baudrate_ = 115200;
  std::string frame_id_;
  bool publish_twist_ = true;
  bool use_gps_time_ = true;
  bool sync_host_clock_ = false;
  int sync_step_threshold_ms_ = 200;

  // ---- 时间戳回退守卫与授时状态 ----
  int64_t last_stamp_nanos_ = 0;
  std::size_t gps_stamp_fallbacks_ = 0;
  std::size_t stamp_jump_rejects_ = 0;  // L3 戳跳变守卫拒绝数，链路统计可见
  double gps_host_offset_ms_ = 0.0;  // 主机钟 - GPS 钟（+ = 主机快），链路统计可见
  std::size_t sync_steps_ = 0;
  std::size_t implausible_logged_ = 0;  // 上次告警时的毒帧门计数（增量告警用）
  std::size_t bad_fix_drops_ = 0;  // 越界经纬度丢弃数（串口错位/半帧，见 publish 处守卫）

  // ---- 解析器与发布器 ----
  ins570d::Parser parser_;
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<TwistStamped>::SharedPtr twist_pub_;

  // ---- 轮询字段缓存（跨帧保持，语义同参考实现）----
  double lat_std_m_ = 0.0, lon_std_m_ = 0.0, alt_std_m_ = 0.0;
  bool pos_std_valid_ = false;
  double roll_std_deg_ = 0.0, pitch_std_deg_ = 0.0, yaw_std_deg_ = 0.0;
  bool att_std_valid_ = false;
  int diff_pos_status_ = -1;
  int satellite_count_ = -1;
  int diff_heading_status_ = -1;
  bool type32_ever_ = false;
  int8_t last_fix_status_ = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;

  // ---- 统计 ----
  std::size_t count_63_ = 0;
  std::size_t count_88_ = 0;
  std::size_t count_total_ = 0;
};

}  // namespace eqm5_ins570d

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<eqm5_ins570d::Ins570dNode>();
  const int rc = node->run();
  rclcpp::shutdown();
  return rc;
}
