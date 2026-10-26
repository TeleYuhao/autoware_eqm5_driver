// eqm5_ins570d 协议解析核心自测。
//
// 按协议表（asensing_ros_driver/INS5711DAA_BDDB0B.md）合成 63/88 字节测试帧：
// 正确的整帧 XOR 与局部校验位、典型值 + 边界值（INT16_MIN/MAX、负角度、
// 高精度经纬度、轮询全类型），断言解析核心全字段，以及 FLU/ENU 转换约定。
// 退出码：0 = 全部通过，1 = 存在失败，2 = 编译由 selftest.sh 负责（不会到这里）。

#include "eqm5_ins570d/ins570d_protocol.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

static int g_pass = 0;
static int g_fail = 0;

// 混合绝对/相对容差：err <= tol * max(1, |want|)。
static void check(const char * name, double got, double want, double tol = 1e-9)
{
  double denom = std::fabs(want) > 1.0 ? std::fabs(want) : 1.0;
  if (std::fabs(got - want) <= tol * denom) {
    ++g_pass;
    return;
  }
  ++g_fail;
  std::printf("FAIL %-40s got=%.12g want=%.12g\n", name, got, want);
}

static void check_int(const char * name, long long got, long long want)
{
  if (got == want) {
    ++g_pass;
    return;
  }
  ++g_fail;
  std::printf("FAIL %-40s got=%lld want=%lld\n", name, got, want);
}

static void check_bool(const char * name, bool got, bool want)
{
  if (got == want) {
    ++g_pass;
    return;
  }
  ++g_fail;
  std::printf("FAIL %-40s got=%d want=%d\n", name, static_cast<int>(got), static_cast<int>(want));
}

// ---- 帧合成：与协议表逐 offset 对应 ----
struct RawFrame
{
  int16_t roll = 0, pitch = 0, yaw = 0;
  int16_t gx = 0, gy = 0, gz = 0;
  int16_t ax = 0, ay = 0, az = 0;
  int32_t lat = 0, lon = 0, alt = 0;
  int16_t vn = 0, ve = 0, vd = 0;
  uint8_t status = 0;
  int16_t d1 = 0, d2 = 0, d3 = 0;
  uint8_t type = 0;
  uint32_t tow_ms = 0;
  uint32_t week = 0;
  bool is88 = false;
  int64_t hp_lat = 0, hp_lon = 0;
  int16_t ngx = 0, ngy = 0, ngz = 0;
};

static void xor_fill(std::vector<uint8_t> & v, std::size_t from, std::size_t to_excl, std::size_t dst)
{
  uint8_t x = 0;
  for (std::size_t i = from; i < to_excl; ++i) x ^= v[i];
  v[dst] = x;
}

static std::vector<uint8_t> build_frame(const RawFrame & r)
{
  std::vector<uint8_t> v(r.is88 ? ins570d::kFrameLen88 : ins570d::kFrameLen63, 0);
  auto p8 = [&v](std::size_t o, uint8_t x) { v[o] = x; };
  auto p16 = [&v](std::size_t o, int16_t x) {
    const uint16_t u = static_cast<uint16_t>(x);
    v[o] = static_cast<uint8_t>(u & 0xFF);
    v[o + 1] = static_cast<uint8_t>(u >> 8);
  };
  auto p32 = [&v](std::size_t o, int32_t x) {
    const uint32_t u = static_cast<uint32_t>(x);
    for (int i = 0; i < 4; ++i) v[o + i] = static_cast<uint8_t>(u >> (8 * i));
  };
  auto p64 = [&v](std::size_t o, int64_t x) {
    const uint64_t u = static_cast<uint64_t>(x);
    for (int i = 0; i < 8; ++i) v[o + i] = static_cast<uint8_t>(u >> (8 * i));
  };

  v[0] = 0xBD;
  v[1] = 0xDB;
  v[2] = 0x0B;
  p16(3, r.roll);
  p16(5, r.pitch);
  p16(7, r.yaw);
  p16(9, r.gx);
  p16(11, r.gy);
  p16(13, r.gz);
  p16(15, r.ax);
  p16(17, r.ay);
  p16(19, r.az);
  p32(21, r.lat);
  p32(25, r.lon);
  p32(29, r.alt);
  p16(33, r.vn);
  p16(35, r.ve);
  p16(37, r.vd);
  p8(39, r.status);
  p16(46, r.d1);
  p16(48, r.d2);
  p16(50, r.d3);
  p32(52, r.tow_ms);
  p8(56, r.type);
  xor_fill(v, 0, 57, 57);    // 局部校验位 1：XOR(0~56)
  p32(58, r.week);
  xor_fill(v, 0, 62, 62);    // 局部校验位 2：XOR(0~61)（63B 帧同时是整帧校验）
  if (r.is88) {
    p64(63, r.hp_lat);
    p64(71, r.hp_lon);
    xor_fill(v, 0, 79, 79);  // 局部校验位 3：XOR(0~78)
    p16(80, r.ngx);
    p16(82, r.ngy);
    p16(84, r.ngz);
    p8(86, 0x00);            // 保留位
  }
  xor_fill(v, 0, v.size() - 1, v.size() - 1);  // 全局校验位：XOR(0~N-2)
  return v;
}

// 解析单帧（独立喂入 + 流结束 flush 兜底），要求恰好产出 1 帧。
static ins570d::InsFrame parse_one(const std::vector<uint8_t> & bytes)
{
  ins570d::Parser p;
  std::vector<ins570d::InsFrame> frames;
  p.feed(bytes.data(), bytes.size(), frames);
  p.flush(frames);
  if (frames.size() != 1) {
    ++g_fail;
    std::printf("FAIL parse_one: expected 1 frame, got %zu\n", frames.size());
    if (frames.empty()) {
      // 返回默认帧，后续断言会继续报错
      return ins570d::InsFrame{};
    }
  } else {
    ++g_pass;
  }
  return frames[0];
}

int main()
{
  const double G = ins570d::kDefaultGravity;  // 9.7883105

  // ========== T1: 63 字节帧，典型值 + type=32（GPS 状态轮询） ==========
  {
    RawFrame r;
    r.roll = 1000;   // 1000 * 360/32768 = 10.986328125 deg
    r.pitch = -800;  // -8.7890625 deg
    r.yaw = 3000;    // 32.958984375 deg
    r.gx = 500;      // 500 * 300/32768 = 4.57763671875 deg/s
    r.gy = -250;     // -2.288818359375
    r.gz = 1000;     // 9.1552734375
    r.ax = 1234;
    r.ay = -567;
    r.az = 8901;
    r.lat = 305000000;    // 30.5 deg
    r.lon = 1145000000;   // 114.5 deg
    r.alt = 23456;        // 23.456 m
    r.vn = 1000;          // 3.0517578125 m/s
    r.ve = -500;          // -1.52587890625
    r.vd = 250;           // 0.762939453125
    r.status = 0x0F;
    r.type = 32;
    r.d1 = 48;   // L1_INT 差分定位
    r.d2 = 23;   // 收星数
    r.d3 = 49;   // WIDE_INT 差分定向
    r.tow_ms = 123456789;  // * 0.00025 = 30864.19725 s
    r.week = 2402;
    r.is88 = false;

    const ins570d::InsFrame f = parse_one(build_frame(r));
    check_int("T1 frame_length", static_cast<long long>(f.frame_length), 63);
    check("T1 roll_deg", f.roll_deg, 10.986328125);
    check("T1 pitch_deg", f.pitch_deg, -8.7890625);
    check("T1 yaw_deg", f.yaw_deg, 32.958984375);
    check("T1 gyro_x_dps", f.gyro_x_dps, 4.57763671875);
    check("T1 gyro_y_dps", f.gyro_y_dps, -2.288818359375);
    check("T1 gyro_z_dps", f.gyro_z_dps, 9.1552734375);
    check("T1 accel_x_mps2", f.accel_x_mps2, 1234.0 * (12.0 / 32768.0) * G);
    check("T1 accel_y_mps2", f.accel_y_mps2, -567.0 * (12.0 / 32768.0) * G);
    check("T1 accel_z_mps2", f.accel_z_mps2, 8901.0 * (12.0 / 32768.0) * G);
    check("T1 latitude_deg", f.latitude_deg, 30.5);
    check("T1 longitude_deg", f.longitude_deg, 114.5);
    check("T1 altitude_m", f.altitude_m, 23.456);
    check("T1 vel_north_mps", f.vel_north_mps, 3.0517578125);
    check("T1 vel_east_mps", f.vel_east_mps, -1.52587890625);
    check("T1 vel_down_mps", f.vel_down_mps, 0.762939453125);
    check_int("T1 ins_status", f.ins_status, 0x0F);
    check_bool("T1 pos_initialized", f.pos_initialized, true);
    check_bool("T1 vel_initialized", f.vel_initialized, true);
    check_bool("T1 att_initialized", f.att_initialized, true);
    check_bool("T1 heading_initialized", f.heading_initialized, true);
    check_int("T1 poll_type", f.poll_type, 32);
    check_int("T1 poll_data1", f.poll_data1, 48);
    check_int("T1 poll_data2", f.poll_data2, 23);
    check_int("T1 poll_data3", f.poll_data3, 49);
    check_int("T1 diff_pos_status", f.diff_pos_status, 48);
    check_int("T1 satellite_count", f.satellite_count, 23);
    check_int("T1 diff_heading_status", f.diff_heading_status, 49);
    check_int("T1 gps_tow_ms", static_cast<long long>(f.gps_tow_ms), 123456789LL);
    check("T1 gps_tow_seconds", f.gps_tow_seconds(), 30864.19725);
    check_int("T1 gps_week", static_cast<long long>(f.gps_week), 2402LL);
    check_bool("T1 gps_time_valid", f.gps_time_valid(), true);
    check_bool("T1 high_precision_valid", f.high_precision_valid, false);
  }

  // ========== T2: 88 字节帧，典型值 + type=0（定位精度轮询）+ 高精度经纬度 ==========
  {
    RawFrame r;
    r.roll = 1365;
    r.pitch = 700;
    r.yaw = -2100;   // 负角度
    r.gx = -1;
    r.gy = 2;
    r.gz = -3;
    r.ax = 100;
    r.ay = 200;
    r.az = 300;
    r.lat = 301234567;
    r.lon = 1141234567;
    r.alt = -123;  // 负高度
    r.vn = -32768;  // 边界：-100 m/s
    r.ve = 0;
    r.vd = 32767;   // 边界：99.9969482421875 m/s
    r.status = 0x05;
    r.type = 0;
    r.d1 = -461;  // exp(-4.61)
    r.d2 = -230;  // exp(-2.30)
    r.d3 = 0;     // exp(0) = 1
    r.tow_ms = 500000;
    r.week = 2400;  // 不 > 2400，gps_time_valid 应为 false
    r.is88 = true;
    r.hp_lat = 3012345678LL;    // 30.12345678 deg
    r.hp_lon = 11412345678LL;   // 114.12345678 deg
    r.ngx = -32768;
    r.ngy = 32767;
    r.ngz = -1234;

    const ins570d::InsFrame f = parse_one(build_frame(r));
    check_int("T2 frame_length", static_cast<long long>(f.frame_length), 88);
    check("T2 roll_deg", f.roll_deg, 1365.0 * 360.0 / 32768.0);
    check("T2 pitch_deg", f.pitch_deg, 700.0 * 360.0 / 32768.0);
    check("T2 yaw_deg", f.yaw_deg, -2100.0 * 360.0 / 32768.0);
    check("T2 gyro_x_dps", f.gyro_x_dps, -1.0 * 300.0 / 32768.0);
    check("T2 gyro_y_dps", f.gyro_y_dps, 2.0 * 300.0 / 32768.0);
    check("T2 gyro_z_dps", f.gyro_z_dps, -3.0 * 300.0 / 32768.0);
    check("T2 accel_x_mps2", f.accel_x_mps2, 100.0 * (12.0 / 32768.0) * G);
    check("T2 accel_y_mps2", f.accel_y_mps2, 200.0 * (12.0 / 32768.0) * G);
    check("T2 accel_z_mps2", f.accel_z_mps2, 300.0 * (12.0 / 32768.0) * G);
    check("T2 latitude_deg", f.latitude_deg, 30.1234567);
    check("T2 longitude_deg", f.longitude_deg, 114.1234567);
    check("T2 altitude_m", f.altitude_m, -0.123);
    check("T2 vel_north_mps", f.vel_north_mps, -100.0);
    check("T2 vel_east_mps", f.vel_east_mps, 0.0);
    check("T2 vel_down_mps", f.vel_down_mps, 99.9969482421875);
    check_int("T2 ins_status", f.ins_status, 0x05);
    check_bool("T2 pos_initialized", f.pos_initialized, true);
    check_bool("T2 vel_initialized", f.vel_initialized, false);
    check_bool("T2 att_initialized", f.att_initialized, true);
    check_bool("T2 heading_initialized", f.heading_initialized, false);
    check_int("T2 poll_type", f.poll_type, 0);
    check("T2 lat_std_m", f.lat_std_m, std::exp(-461.0 / 100.0));
    check("T2 lon_std_m", f.lon_std_m, std::exp(-230.0 / 100.0));
    check("T2 alt_std_m", f.alt_std_m, 1.0);
    check_bool("T2 gps_time_valid", f.gps_time_valid(), false);  // week=2400 不大于 2400
    check_bool("T2 high_precision_valid", f.high_precision_valid, true);
    check("T2 hp_latitude_deg", f.hp_latitude_deg, 30.12345678);
    check("T2 hp_longitude_deg", f.hp_longitude_deg, 114.12345678);
    check("T2 accel_ng_x_mps2", f.accel_ng_x_mps2, -32768.0 * (12.0 / 32768.0) * G);
    check("T2 accel_ng_y_mps2", f.accel_ng_y_mps2, 32767.0 * (12.0 / 32768.0) * G);
    check("T2 accel_ng_z_mps2", f.accel_ng_z_mps2, -1234.0 * (12.0 / 32768.0) * G);
  }

  // ========== T3: 88 字节帧，全 INT16 边界 + 64 位高精度边界 ==========
  {
    RawFrame r;
    r.roll = 32767;    // 359.989013671875 deg
    r.pitch = -32768;  // -360 deg
    r.yaw = -32768;    // 负角度边界 -360 deg
    r.gx = 32767;
    r.gy = -32768;
    r.gz = 32767;
    r.ax = -32768;  // -12G
    r.ay = 32767;
    r.az = -32768;
    r.lat = 2147483647;   // INT32_MAX -> 214.7483647 deg
    r.lon = -2147483648;  // INT32_MIN -> -214.7483648 deg
    r.alt = 2147483647;   // 2147483.647 m
    r.vn = -32768;
    r.ve = 32767;
    r.vd = -32768;
    r.status = 0x00;
    r.type = 1;
    r.d1 = -32768;  // exp(-327.68)
    r.d2 = 32767;
    r.d3 = 1;
    r.tow_ms = 4294967295U;  // UINT32_MAX
    r.week = 4294967295U;
    r.is88 = true;
    r.hp_lat = 9223372036854775807LL;   // INT64_MAX -> 92233720.36854775807 deg
    r.hp_lon = -9223372036854775807LL;  // INT64_MIN+1
    r.ngx = 32767;
    r.ngy = -32768;
    r.ngz = 0;

    const ins570d::InsFrame f = parse_one(build_frame(r));
    check("T3 roll_deg", f.roll_deg, 359.989013671875);
    check("T3 pitch_deg", f.pitch_deg, -360.0);
    check("T3 yaw_deg", f.yaw_deg, -360.0);
    check("T3 gyro_x_dps", f.gyro_x_dps, 32767.0 * 300.0 / 32768.0);
    check("T3 gyro_y_dps", f.gyro_y_dps, -300.0);
    check("T3 gyro_z_dps", f.gyro_z_dps, 32767.0 * 300.0 / 32768.0);
    check("T3 accel_x_mps2", f.accel_x_mps2, -12.0 * G);
    check("T3 accel_y_mps2", f.accel_y_mps2, 32767.0 * (12.0 / 32768.0) * G);
    check("T3 accel_z_mps2", f.accel_z_mps2, -12.0 * G);
    check("T3 latitude_deg", f.latitude_deg, 214.7483647);
    check("T3 longitude_deg", f.longitude_deg, -214.7483648);
    check("T3 altitude_m", f.altitude_m, 2147483.647);
    check("T3 vel_north_mps", f.vel_north_mps, -100.0);
    check("T3 vel_east_mps", f.vel_east_mps, 99.9969482421875);
    check("T3 vel_down_mps", f.vel_down_mps, -100.0);
    check_bool("T3 pos_initialized", f.pos_initialized, false);
    check_int("T3 poll_type", f.poll_type, 1);
    check("T3 north_vel_std_mps", f.north_vel_std_mps, std::exp(-327.68));
    check("T3 east_vel_std_mps", f.east_vel_std_mps, std::exp(327.67));
    check("T3 ground_vel_std_mps", f.ground_vel_std_mps, std::exp(0.01));
    check_int("T3 gps_tow_ms", static_cast<long long>(f.gps_tow_ms), 4294967295LL);
    check_int("T3 gps_week", static_cast<long long>(f.gps_week), 4294967295LL);
    check("T3 hp_latitude_deg", f.hp_latitude_deg, 9223372036854775807.0 * 1e-8);
    check("T3 hp_longitude_deg", f.hp_longitude_deg, -9223372036854775807.0 * 1e-8);
    check("T3 accel_ng_x_mps2", f.accel_ng_x_mps2, 32767.0 * (12.0 / 32768.0) * G);
    check("T3 accel_ng_y_mps2", f.accel_ng_y_mps2, -12.0 * G);
    check("T3 accel_ng_z_mps2", f.accel_ng_z_mps2, 0.0);
  }

  // ========== T4: 轮询类型 2 / 22 / 33 解释 ==========
  {
    RawFrame r;
    r.roll = 0;
    r.pitch = 0;
    r.yaw = 0;
    r.type = 2;  // 姿态精度
    r.d1 = 69;   // exp(0.69) ≈ 1.99372 deg
    r.d2 = -69;
    r.d3 = 461;
    ins570d::InsFrame f = parse_one(build_frame(r));
    check("T4 roll_std_deg", f.roll_std_deg, std::exp(0.69));
    check("T4 pitch_std_deg", f.pitch_std_deg, std::exp(-0.69));
    check("T4 yaw_std_deg", f.yaw_std_deg, std::exp(4.61));

    r.type = 22;  // 温度
    r.d1 = 2000;  // 2000 * 200/32768 = 12.20703125 ℃
    f = parse_one(build_frame(r));
    check("T4 temperature_c", f.temperature_c, 12.20703125);

    r.type = 33;  // 轮速状态
    r.d2 = 1;
    f = parse_one(build_frame(r));
    check_bool("T4 wheel_speed_available(d2=1)", f.wheel_speed_available, true);
    r.d2 = 0;
    f = parse_one(build_frame(r));
    check_bool("T4 wheel_speed_available(d2=0)", f.wheel_speed_available, false);

    // 未知轮询类型：原始字段仍可读，解释字段保持默认
    r.type = 200;
    r.d1 = 111;
    f = parse_one(build_frame(r));
    check_int("T4 unknown type poll_type", f.poll_type, 200);
    check_int("T4 unknown type poll_data1", f.poll_data1, 111);
  }

  // ========== T5: XOR 破坏 -> 拒帧重同步；噪声前缀；帧间垃圾字节 ==========
  {
    RawFrame good;
    good.roll = 100;
    good.yaw = 200;
    good.type = 32;
    good.d1 = 16;
    good.d2 = 10;
    good.d3 = 16;
    good.week = 2402;
    good.is88 = false;
    std::vector<uint8_t> g = build_frame(good);

    // 破坏一帧：全零载荷帧（除帧头与校验位外无 0xBD，保证重同步路径确定），
    // payload 中 1 字节翻转（offset 10，避开帧头）。
    RawFrame bad_r;
    std::vector<uint8_t> bad = build_frame(bad_r);
    bad[10] ^= 0x55;

    // 拼流：噪声(含假帧头 BD 00 00) + 好帧 + 坏帧 + 垃圾 + 好帧
    std::vector<uint8_t> stream;
    const uint8_t noise[] = {0x01, 0xBD, 0x00, 0x00, 0xFF, 0x7E};
    stream.insert(stream.end(), noise, noise + sizeof(noise));
    stream.insert(stream.end(), g.begin(), g.end());
    stream.insert(stream.end(), bad.begin(), bad.end());
    const uint8_t mid[] = {0xAA, 0xBB};
    stream.insert(stream.end(), mid, mid + sizeof(mid));
    stream.insert(stream.end(), g.begin(), g.end());

    ins570d::Parser p;
    std::vector<ins570d::InsFrame> frames;
    p.feed(stream.data(), stream.size(), frames);
    p.flush(frames);  // 流结束：尾部不足 88 的 63B 帧由 flush 兜底
    check_int("T5 frames parsed", static_cast<long long>(frames.size()), 2LL);
    check_int("T5 xor_fail_count", static_cast<long long>(p.xor_fail_count()), 1LL);
    check_int("T5 leftover buffer", static_cast<long long>(p.buffered_bytes()), 0LL);
    if (frames.size() == 2) {
      check("T5 frame0 roll_deg", frames[0].roll_deg, 100.0 * 360.0 / 32768.0);
      check("T5 frame1 roll_deg", frames[1].roll_deg, 100.0 * 360.0 / 32768.0);
    }
  }

  // ========== T6: 分片喂入（模拟串口零散到达）与不完整 88 帧等待 ==========
  {
    RawFrame r;
    r.roll = 777;
    r.is88 = true;
    r.hp_lat = 3050000000LL;  // 30.5 deg
    r.hp_lon = 11450000000LL;
    std::vector<uint8_t> bytes = build_frame(r);

    ins570d::Parser p;
    std::vector<ins570d::InsFrame> frames;
    for (std::size_t i = 0; i < bytes.size(); i += 7) {  // 7 字节一片
      std::size_t n = std::min<std::size_t>(7, bytes.size() - i);
      p.feed(bytes.data() + i, n, frames);
    }
    check_int("T6 chunked frames", static_cast<long long>(frames.size()), 1LL);
    if (frames.size() == 1) {
      check_int("T6 frame_length", static_cast<long long>(frames[0].frame_length), 88LL);
      check("T6 hp_latitude_deg", frames[0].hp_latitude_deg, 30.5);
      check("T6 hp_longitude_deg", frames[0].hp_longitude_deg, 114.5);
    }

    // 88 帧只喂 87 字节：处于 [63,87] 等待区间，63 校验失败应等待而非误判
    RawFrame r88;
    r88.roll = 555;
    r88.is88 = true;
    std::vector<uint8_t> b88 = build_frame(r88);
    ins570d::Parser p2;
    std::vector<ins570d::InsFrame> fr2;
    p2.feed(b88.data(), 87, fr2);
    check_int("T6 partial-88 frames", static_cast<long long>(fr2.size()), 0LL);
    check_int("T6 partial-88 buffered", static_cast<long long>(p2.buffered_bytes()), 87LL);
    p2.feed(b88.data() + 87, 1, fr2);
    check_int("T6 completed frames", static_cast<long long>(fr2.size()), 1LL);

    // 63 帧只喂 62 字节：帧头已在缓冲区头部，不足最短帧长，应等待
    RawFrame r63;
    r63.is88 = false;
    std::vector<uint8_t> b63 = build_frame(r63);
    ins570d::Parser p3;
    std::vector<ins570d::InsFrame> fr3;
    p3.feed(b63.data(), 62, fr3);
    check_int("T6 partial-63 frames", static_cast<long long>(fr3.size()), 0LL);
    check_int("T6 partial-63 buffered", static_cast<long long>(p3.buffered_bytes()), 62LL);
  }

  // ========== T7: FLU / ENU 转换约定（对照 ROS1 参考实现公式） ==========
  {
    RawFrame r;
    r.roll = 10;
    r.pitch = -5;  // 解析后 pitch_deg = -5*360/32768
    r.yaw = 3000;
    ins570d::InsFrame f = parse_one(build_frame(r));

    // 参考公式：roll 不变、pitch 取反、yaw = 90deg - yaw 后 wrap
    const ins570d::FluRpy flu = ins570d::to_flu_rpy(f);
    const double expect_roll = f.roll_deg * ins570d::kDeg2Rad;
    const double expect_pitch = -f.pitch_deg * ins570d::kDeg2Rad;
    check("T7 flu roll", flu.roll, expect_roll);
    check("T7 flu pitch (取反)", flu.pitch, expect_pitch);
    // yaw：90 - 32.958984375 = 57.041015625 deg
    check("T7 flu yaw (ENU 化)", flu.yaw, 57.041015625 * ins570d::kDeg2Rad);

    // 负角度 + wrap：yaw_raw 使 90-yaw 落到 (180, 360]
    RawFrame r2;
    r2.roll = 0;
    r2.pitch = 0;
    r2.yaw = -9000;  // -98.876953125 deg -> 90-(-98.88)=188.88 -> wrap 到 -171.123046875
    ins570d::InsFrame f2 = parse_one(build_frame(r2));
    const ins570d::FluRpy flu2 = ins570d::to_flu_rpy(f2);
    check("T7 flu yaw wrap", flu2.yaw, (90.0 + 98.876953125 - 360.0) * ins570d::kDeg2Rad);

    // 四元数：纯 yaw 90deg -> (w,z)=(0.7071,0.7071)
    ins570d::FluRpy pure;
    pure.yaw = ins570d::kPi / 2.0;
    const ins570d::Quaternion q = ins570d::rpy_to_quaternion(pure);
    check("T7 quat w (yaw=90deg)", q.w, std::sqrt(0.5));
    check("T7 quat x (yaw=90deg)", q.x, 0.0);
    check("T7 quat y (yaw=90deg)", q.y, 0.0);
    check("T7 quat z (yaw=90deg)", q.z, std::sqrt(0.5));

    // NED -> ENU
    const ins570d::EnuVelocity v = ins570d::ned_to_enu(1.0, 2.0, 3.0);
    check("T7 enu x (east)", v.x, 2.0);
    check("T7 enu y (north)", v.y, 1.0);
    check("T7 enu z (up, 取反)", v.z, -3.0);
  }

  // ========== T8: 自定义重力系数 ==========
  {
    RawFrame r;
    r.ax = 2730;  // 2730 * 12/32768 ≈ 0.99976 G
    r.is88 = false;
    ins570d::Parser p(9.80665);
    std::vector<ins570d::InsFrame> frames;
    const std::vector<uint8_t> b = build_frame(r);
    p.feed(b.data(), b.size(), frames);
    p.flush(frames);
    if (frames.size() == 1) {
      check("T8 custom gravity", frames[0].accel_x_mps2, 2730.0 * (12.0 / 32768.0) * 9.80665);
    } else {
      check_int("T8 frames", static_cast<long long>(frames.size()), 1LL);
    }
  }

  // ========== T9: GPS 时间 -> Unix 纳秒（UTC，扣 18s 跳秒） ==========
  {
    // GPS 纪元本身：week=0, tow=18s（GPS 领先 UTC 18s）-> 1980-01-06 00:00:00 UTC
    check_int(
      "T9 gps epoch (w0,tow18)",
      ins570d::gps_week_tow_to_unix_nanos(0, 18.0),
      315964800LL * 1000000000LL);
    // 2026-01-01 00:00:00 UTC = Unix 1767225600。距 GPS 纪元 1451260800s =
    // 2399 周余 345600s；GPS 领先 18s 故 tow = 345600 + 18 = 345618。
    check_int(
      "T9 2026-01-01 (w2399,tow345618)",
      ins570d::gps_week_tow_to_unix_nanos(2399, 345618.0),
      1767225600LL * 1000000000LL);
    // 0.25ms 分辨率：tow 相邻 tick 差恰为 250000 ns，且 llround 无浮点漂移
    const int64_t a = ins570d::gps_week_tow_to_unix_nanos(2400, 100.0);
    const int64_t b = ins570d::gps_week_tow_to_unix_nanos(2400, 100.00025);
    check_int("T9 tick resolution", b - a, 250000LL);
    // 周翻转：tow=604800（一周末尾）进位到下周 0
    check_int(
      "T9 week rollover",
      ins570d::gps_week_tow_to_unix_nanos(2401, 0.0) -
        ins570d::gps_week_tow_to_unix_nanos(2400, 604800.0),
      0LL);
  }

  std::printf("\n==== eqm5_ins570d protocol selftest: %d passed, %d failed ====\n", g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}
