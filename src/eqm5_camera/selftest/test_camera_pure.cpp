/*
 * eqm5_camera 纯逻辑自检（无 ROS、无第三方依赖，g++ 可独立编译——对齐
 * eqm5_ins570d selftest 惯例）。退出码 0 = 全部通过。
 *
 * 用法: test_camera_pure <hb_j5dev.json 路径>
 */
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <thread>
#include <vector>

#include "eqm5_camera/camera_intrinsics.h"
#include "eqm5_camera/camera_naming.h"
#include "eqm5_camera/raw_vic_pipeline.hpp"
#include "eqm5_camera/stamp_offset.h"
#include "frame_gate.hpp"
#include "frame_pool.hpp"
#include "../src/image_publisher_base.h"

static int g_total = 0;
static int g_failed = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    ++g_total;                                                             \
    if (!(cond)) {                                                         \
      ++g_failed;                                                          \
      std::printf("[FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);        \
    }                                                                      \
  } while (0)

#define CHECK_EQ_STR(actual, expect)                                       \
  do {                                                                     \
    ++g_total;                                                             \
    if ((actual) != (expect)) {                                            \
      ++g_failed;                                                          \
      std::printf("[FAIL] %s:%d  实际=\"%s\" 期望=\"%s\"\n", __FILE__,      \
                  __LINE__, (actual).c_str(), std::string(expect).c_str());\
    }                                                                      \
  } while (0)

using eqm5_camera::expand_mask;
using eqm5_camera::filter_known_ports;
using eqm5_camera::camera_index;

static bool eq_vec(const std::vector<int> & a, const std::vector<int> & b)
{
  return a == b;
}

static void test_expand_mask()
{
  CHECK(eq_vec(expand_mask(223), {0, 1, 2, 3, 4, 6, 7}));  // 本车 7 路
  CHECK(eq_vec(expand_mask(15), {0, 1, 2, 3}));            // 0b1111
  CHECK(eq_vec(expand_mask(1), {0}));
  CHECK(eq_vec(expand_mask(0), {0, 1, 2, 3}));             // <=0 回退默认 0..3（旧版语义）
  CHECK(eq_vec(expand_mask(-5), {0, 1, 2, 3}));
  CHECK(eq_vec(expand_mask(256), {8}));                    // 越界端口交给过滤层处理
}

static void test_filter_and_rank()
{
  const std::vector<int> port_ids = {0, 1, 2, 3, 4, 6, 7};  // 5 号槽空
  CHECK(eq_vec(filter_known_ports(expand_mask(223), port_ids), {0, 1, 2, 3, 4, 6, 7}));
  CHECK(eq_vec(filter_known_ports(expand_mask(255), port_ids), {0, 1, 2, 3, 4, 6, 7}));  // 5 被滤掉
  CHECK(eq_vec(filter_known_ports({5}, port_ids), {}));    // 空槽单独出现 → 空
  CHECK(eq_vec(filter_known_ports({0, 5, 7}, port_ids), {0, 7}));

  // camIdx = 占用端口升序排名（0 起）：不连续端口时 != pipeid
  CHECK(camera_index(port_ids, 0) == 0);
  CHECK(camera_index(port_ids, 4) == 4);
  CHECK(camera_index(port_ids, 6) == 5);   // 6 号端口排第 6（5 号槽空挡）
  CHECK(camera_index(port_ids, 7) == 6);
  CHECK(camera_index(port_ids, 5) == -1);  // 不在配置
  CHECK(camera_index({}, 0) == -1);
}

static void test_topics()
{
  CHECK_EQ_STR(eqm5_camera::compressed_topic(0), "sensing/camera/camera_01/image/compressed");
  CHECK_EQ_STR(eqm5_camera::compressed_topic(6), "sensing/camera/camera_07/image/compressed");
  CHECK_EQ_STR(eqm5_camera::raw_topic(0), "sensing/camera/camera_01/image_raw");
  CHECK_EQ_STR(eqm5_camera::raw_topic(5), "sensing/camera/camera_06/image_raw");
  CHECK_EQ_STR(eqm5_camera::frame_id(0), "camera_01_optical_link");
  CHECK_EQ_STR(eqm5_camera::frame_id(6), "camera_07_optical_link");

  // camera_info 话题派生：压缩链剥 2 段、raw 链剥 1 段；畸形输入返回空串
  CHECK_EQ_STR(eqm5_camera::derived_camera_info_topic(
      "sensing/camera/camera_01/image/compressed", 2),
    "sensing/camera/camera_01/camera_info");
  CHECK_EQ_STR(eqm5_camera::derived_camera_info_topic(
      "sensing/camera/camera_06/image_raw", 1),
    "sensing/camera/camera_06/camera_info");
  CHECK_EQ_STR(eqm5_camera::derived_camera_info_topic("nosegments", 2), "");
  CHECK_EQ_STR(eqm5_camera::derived_camera_info_topic("/image/compressed", 2), "");  // <base> 为空
}

static void test_scan_port_ids(const std::string & json_path)
{
  {
    std::ifstream file(json_path);
    CHECK(file.good());
    if (!file.good()) {
      return;
    }
    std::stringstream ss;
    ss << file.rdbuf();
    const auto ids = eqm5_camera::scan_port_ids(ss.str());
    CHECK(eq_vec(ids, {0, 1, 2, 3, 4, 6, 7}));  // 真实车端配置：5 号槽空
  }

  // 合成边界：port_10、port_2x（非法键名）、重复键
  const auto ids2 = eqm5_camera::scan_port_ids(
    R"({"port_2": {}, "port_10": {}, "port_2x": {}, "port_0": {}})");
  CHECK(eq_vec(ids2, {0, 2, 10}));
  CHECK(eq_vec(eqm5_camera::scan_port_ids("{}"), {}));
  CHECK(eq_vec(eqm5_camera::scan_port_ids("not json"), {}));
}

static void test_frame_gate()
{
  // 15s @ 15fps 采集、cap=10：首帧放行 + Bresenham 精确 10fps → 150 帧
  FrameGate gate(10);
  int allowed = 0;
  const long long step_ns = 1000000000LL / 15;  // 66,666,666
  for (int i = 0; i < 225; ++i) {
    struct timespec ts {(time_t)(i * step_ns / 1000000000LL),
      (long)(i * step_ns % 1000000000LL)};
    if (gate.allow(ts)) {
      ++allowed;
    }
  }
  CHECK(allowed == 150);

  // cap<=0 不限流
  FrameGate uncapped(0);
  int allowed2 = 0;
  for (int i = 0; i < 225; ++i) {
    struct timespec ts {i, 0};
    if (uncapped.allow(ts)) {
      ++allowed2;
    }
  }
  CHECK(allowed2 == 225);

  // 时间戳倒退/抖动被钳位消化，不崩溃不补发
  FrameGate jitter(10);
  struct timespec t0 {100, 0};
  CHECK(jitter.allow(t0));                 // 首帧放行
  struct timespec t_back {99, 0};          // 倒退 1s → dt 钳到 1ms
  (void)jitter.allow(t_back);
  struct timespec t_big {3600, 0};         // 断流 1h → dt 钳到 1s，不补发
  CHECK(jitter.allow(t_big));
}

static void test_stamp_offset()
{
  // 正偏移进位
  struct timespec t {100, 500000000L};
  t = eqm5_camera::apply_stamp_offset(t, 600000000LL);
  CHECK(t.tv_sec == 101 && t.tv_nsec == 100000000L);
  // 负偏移借位
  struct timespec t2 {100, 500000000L};
  t2 = eqm5_camera::apply_stamp_offset(t2, -600000000LL);
  CHECK(t2.tv_sec == 99 && t2.tv_nsec == 900000000L);
  // 0 补偿原样返回
  struct timespec t3 {7, 8};
  struct timespec t3_in = t3;
  t3 = eqm5_camera::apply_stamp_offset(t3, 0);
  CHECK(t3.tv_sec == t3_in.tv_sec && t3.tv_nsec == t3_in.tv_nsec);

  // 取值优先级：参数非 0 优先；参数 0 回退环境变量；都没有 = 0
  unsetenv("CAMERA_STAMP_OFFSET_NS");
  CHECK(eqm5_camera::resolve_stamp_offset_ns(0) == 0);
  setenv("CAMERA_STAMP_OFFSET_NS", "-35500000", 1);
  CHECK(eqm5_camera::resolve_stamp_offset_ns(0) == -35500000LL);  // 旧方式（环境变量）
  CHECK(eqm5_camera::resolve_stamp_offset_ns(123) == 123);        // 参数优先
  unsetenv("CAMERA_STAMP_OFFSET_NS");
  CHECK(eqm5_camera::resolve_stamp_offset_ns(0) == 0);
}

static void test_frame_pool()
{
  using eqm5_camera::FramePool;

  // 构造后全空闲：倒序入列使槽 0 先被取（与 raw 链 inline 帧池同款）
  {
    FramePool pool(3);
    CHECK(pool.try_acquire() == 0);
    CHECK(pool.try_acquire() == 1);
    CHECK(pool.try_acquire() == 2);
    CHECK(pool.try_acquire() == -1);  // 池满 = 调用方丢帧
  }

  // FIFO：同序进出，不乱序
  {
    FramePool pool(2);
    const int a = pool.try_acquire();
    const int b = pool.try_acquire();
    pool.submit(a);
    pool.submit(b);
    CHECK(pool.take() == a);
    CHECK(pool.take() == b);
  }

  // recycle 归还后槽可复用
  {
    FramePool pool(1);
    const int a = pool.try_acquire();
    CHECK(pool.try_acquire() == -1);
    pool.submit(a);
    CHECK(pool.take() == a);
    pool.recycle(a);
    CHECK(pool.try_acquire() == a);
  }

  // 空池阻塞 take：submit 在别的线程唤醒
  {
    FramePool pool(1);
    const int a = pool.try_acquire();
    std::thread writer([&]() {pool.submit(a);});
    CHECK(pool.take() == a);
    writer.join();
    pool.recycle(a);
  }

  // stop 唤醒阻塞中的 take 并使其返回 -1；此后 take 恒 -1
  {
    FramePool pool(1);
    std::thread stopper([&]() {pool.stop();});
    CHECK(pool.take() == -1);
    stopper.join();
    CHECK(pool.take() == -1);
  }

  // stop 后 submit 的帧被弃（take 不再出队），不崩溃
  {
    FramePool pool(1);
    pool.stop();
    const int a = pool.try_acquire();  // 槽调度仍自洽
    CHECK(a >= 0);
    pool.submit(a);
    CHECK(pool.take() == -1);
    pool.recycle(a);
  }
}

static void test_intrinsics()
{
  CHECK(sizeof(g_CamIntrinsics) / sizeof(g_CamIntrinsics[0]) == 7);
  for (int i = 0; i < 7; ++i) {
    const SCameraIntrinsics & in = g_CamIntrinsics[i];
    CHECK(in.K[0] > 0.0 && in.K[4] > 0.0);   // fx/fy
    CHECK(in.K[8] == 1.0);
    // D 长度口径：8 → rational_polynomial，4 → equidistant（yaml 的 plumb_bob 已过期）
    CHECK((in.nD == 8 && std::string(in.distortion_model) == "rational_polynomial") ||
      (in.nD == 4 && std::string(in.distortion_model) == "equidistant"));
  }
  // 行序守卫（2026-11-24 实车出图终验）：行 = 话题号-1，但话题挂的物理相机 ≠ 同号档案——
  // 端口序与档案序七路全部错位（曾按"端口序=档案序"把七路内外参全挂错，融合链全 0 标签）。
  // 以各档案 fx 签名（七路互不相同）锁行序，换相机/换接线后须重做终验再改此处。
  static const int kTopicArchive[7] = {7, 3, 4, 6, 1, 5, 2};  // 话题 camera_0N → 标定档案号
  static const double kArchiveFx[8] = {0.0,
    3666.662139287,   // Camera1 前视30°
    1016.833375084,   // Camera2 前视120°
    1015.909848474,   // Camera3 后视
    517.6811052247,   // Camera4 前环视
    516.8996968662,   // Camera5 后环视
    518.1534203230,   // Camera6 左环视
    517.7707867116};  // Camera7 右环视
  for (int i = 0; i < 7; ++i) {
    const double fx = g_CamIntrinsics[i].K[0];
    const double want = kArchiveFx[kTopicArchive[i]];
    CHECK(want - 1e-9 < fx && fx < want + 1e-9);  // 行序 = {右环视,后视,前环视,左环视,前视30°,后环视,前视120°}
    CHECK_EQ_STR(eqm5_camera::frame_id(i), "camera_0" + std::to_string(i + 1) + "_optical_link");
  }
}

namespace
{
class FakeDirectImagePub final : public eqm5_camera::IImagePub
{
public:
  bool PublishDirect(
    struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn) override
  {
    if (alloc_bytes == 0 || !fill_fn) {
      return false;
    }
    std::vector<unsigned char> buf(alloc_bytes, 0);
    const int written = fill_fn(buf.data(), alloc_bytes);
    if (written <= 0 || static_cast<std::size_t>(written) > alloc_bytes) {
      return false;
    }
    buf.resize(static_cast<std::size_t>(written));
    last_ts = st_time;
    last_payload = std::move(buf);
    ++publish_count;
    return true;
  }

  int publish_count = 0;
  struct timespec last_ts {};
  std::vector<unsigned char> last_payload;
};
}  // namespace

static void test_image_pub_contract()
{
  FakeDirectImagePub pub;
  struct timespec ts {123, 456};

  // 直填写入并支持实际长度收缩
  const bool ok = pub.PublishDirect(
    ts, 16, [](unsigned char * dst, std::size_t cap) -> int {
      CHECK(cap == 16);
      dst[0] = 0xAA;
      dst[1] = 0xBB;
      dst[2] = 0xCC;
      return 3;
    });
  CHECK(ok);
  CHECK(pub.publish_count == 1);
  CHECK(pub.last_ts.tv_sec == 123 && pub.last_ts.tv_nsec == 456);
  CHECK(pub.last_payload.size() == 3);
  CHECK(pub.last_payload[0] == 0xAA && pub.last_payload[1] == 0xBB && pub.last_payload[2] == 0xCC);

  // fill_fn 返回 <= 0 时取消发布
  CHECK(!pub.PublishDirect(ts, 8, [](unsigned char *, std::size_t) -> int { return 0; }));
  CHECK(pub.publish_count == 1);

  // 兼容 Publisher(ts, data, len) 经 PublishDirect 转发
  const unsigned char raw[4] = {1, 2, 3, 4};
  const struct timespec ts2 {200, 300};
  CHECK(pub.Publisher(ts2, raw, 4));
  CHECK(pub.publish_count == 2);
  CHECK(pub.last_ts.tv_sec == 200 && pub.last_ts.tv_nsec == 300);
  CHECK(pub.last_payload == std::vector<unsigned char>({1, 2, 3, 4}));
  CHECK(!pub.Publisher(ts, nullptr, 4));
  CHECK(!pub.Publisher(ts, raw, 0));
  CHECK(pub.publish_count == 2);
}

static void test_raw_vic_pipeline()
{
  using eqm5_camera::RawConvertMode;
  using eqm5_camera::RawDispatchStatus;
  using eqm5_camera::copy_rgb24_with_pitch;
  using eqm5_camera::dispatch_raw_slot;
  using eqm5_camera::select_raw_convert_mode;
  using eqm5_camera::uses_hardware_vic;

  // 1. VIC 模式选择与自动降级状态机：
  //    优先 RGB；RGB 失败后降级 BGRA；均失败回退 CpuFallback
  {
    int rgb_calls = 0;
    int bgra_calls = 0;
    const auto mode = select_raw_convert_mode(
      [&]() { ++rgb_calls; return true; },
      [&]() { ++bgra_calls; return true; });
    CHECK(mode == RawConvertMode::VicRgb);
    CHECK(uses_hardware_vic(mode));
    CHECK(rgb_calls == 1 && bgra_calls == 0);  // RGB 成功时不探测 BGRA
  }
  {
    int rgb_calls = 0;
    int bgra_calls = 0;
    const auto mode = select_raw_convert_mode(
      [&]() { ++rgb_calls; return false; },
      [&]() { ++bgra_calls; return true; });
    CHECK(mode == RawConvertMode::VicBgra);
    CHECK(uses_hardware_vic(mode));
    CHECK(rgb_calls == 1 && bgra_calls == 1);
  }
  {
    int rgb_calls = 0;
    int bgra_calls = 0;
    const auto mode = select_raw_convert_mode(
      [&]() { ++rgb_calls; return false; },
      [&]() { ++bgra_calls; return false; });
    CHECK(mode == RawConvertMode::CpuFallback);
    CHECK(!uses_hardware_vic(mode));
    CHECK(rgb_calls == 1 && bgra_calls == 1);
  }

  // 2. RGB 模式下按行 pitch 拷贝（紧致 pitch 与带对齐填充 pitch）
  {
    const uint8_t packed[12] = {
      1, 2, 3, 4, 5, 6,
      7, 8, 9, 10, 11, 12};
    uint8_t dst[12] = {};
    CHECK(copy_rgb24_with_pitch(packed, 6, dst, 2, 2));
    CHECK(std::vector<uint8_t>(dst, dst + 12) ==
          std::vector<uint8_t>(packed, packed + 12));

    // src_pitch = 10（每行末尾 4 字节对齐填充）
    const uint8_t padded[20] = {
      11, 12, 13, 14, 15, 16, 0xEE, 0xEE, 0xEE, 0xEE,
      21, 22, 23, 24, 25, 26, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t dst2[12] = {};
    CHECK(copy_rgb24_with_pitch(padded, 10, dst2, 2, 2));
    CHECK(std::vector<uint8_t>(dst2, dst2 + 12) ==
          std::vector<uint8_t>({11, 12, 13, 14, 15, 16, 21, 22, 23, 24, 25, 26}));

    // 非法输入拒绝
    CHECK(!copy_rgb24_with_pitch(nullptr, 6, dst, 2, 2));
    CHECK(!copy_rgb24_with_pitch(packed, 6, nullptr, 2, 2));
    CHECK(!copy_rgb24_with_pitch(packed, 5, dst, 2, 2));  // pitch < width*3
    CHECK(!copy_rgb24_with_pitch(packed, 6, dst, 0, 2));
  }

  // 3. FrameGate 放行 -> 有界池获取/满池丢帧/失败归还/成功入队行为
  {
    FrameGate gate(10);  // 10 fps = 100ms 周期
    eqm5_camera::FramePool pool(2);
    int fill_calls = 0;

    // 首帧放行并占槽 0
    struct timespec t0 {1, 0};
    CHECK(dispatch_raw_slot(gate, pool, t0, [&](int idx) {
      ++fill_calls;
      CHECK(idx == 0);
      return true;
    }) == RawDispatchStatus::Submitted);
    CHECK(fill_calls == 1);

    // 10ms 后被 FrameGate 限流跳过，不占槽、不触发转换
    struct timespec t1 {1, 10000000L};
    CHECK(dispatch_raw_slot(gate, pool, t1, [&](int) {
      ++fill_calls;
      return true;
    }) == RawDispatchStatus::GatedOut);
    CHECK(fill_calls == 1);

    // 100ms 后放行并占槽 1
    struct timespec t2 {1, 100000000L};
    CHECK(dispatch_raw_slot(gate, pool, t2, [&](int idx) {
      ++fill_calls;
      CHECK(idx == 1);
      return true;
    }) == RawDispatchStatus::Submitted);
    CHECK(fill_calls == 2);

    // 200ms 后 FrameGate 放行但两槽均在就绪队列未消费：池满直接丢本帧且不调转换
    struct timespec t3 {1, 200000000L};
    CHECK(dispatch_raw_slot(gate, pool, t3, [&](int) {
      ++fill_calls;
      return true;
    }) == RawDispatchStatus::PoolFullDrop);
    CHECK(fill_calls == 2);

    // 消费一帧并归还槽 0
    const int consumed = pool.take();
    CHECK(consumed == 0);
    pool.recycle(consumed);

    // 300ms 后转换失败：槽 0 必须自动归还，不可泄漏
    struct timespec t4 {1, 300000000L};
    CHECK(dispatch_raw_slot(gate, pool, t4, [&](int idx) {
      ++fill_calls;
      CHECK(idx == 0);
      return false;
    }) == RawDispatchStatus::FillFailed);
    CHECK(fill_calls == 3);

    // 400ms 后槽 0 仍可被再次获取并成功入队
    struct timespec t5 {1, 400000000L};
    CHECK(dispatch_raw_slot(gate, pool, t5, [&](int idx) {
      ++fill_calls;
      CHECK(idx == 0);
      return true;
    }) == RawDispatchStatus::Submitted);
    CHECK(fill_calls == 4);
    CHECK(pool.take() == 1);
    CHECK(pool.take() == 0);
    pool.stop();
  }
}

static void test_jpeg_three_slot_pool_and_ts_fifo()
{
  using eqm5_camera::FramePool;

  // 3 槽池 + 时间戳 FIFO 对齐 + 池满非阻塞丢帧
  struct SlotStub {
    struct timespec ts {};
    unsigned char tag = 0;
  };
  std::vector<SlotStub> slots(3);
  FramePool pool(3);
  FakeDirectImagePub pub;

  const struct timespec t0 {100, 1000};
  const struct timespec t1 {100, 2000};
  const struct timespec t2 {100, 3000};
  const struct timespec t_drop {100, 3500};
  const struct timespec t3 {100, 4000};

  int s0 = pool.try_acquire();
  int s1 = pool.try_acquire();
  int s2 = pool.try_acquire();
  CHECK(s0 >= 0 && s1 >= 0 && s2 >= 0);
  CHECK(pool.try_acquire() == -1);  // 3 槽全忙：丢掉 t_drop，不阻塞采集线程
  (void)t_drop;

  slots[s0] = {t0, 0x10};
  slots[s1] = {t1, 0x20};
  slots[s2] = {t2, 0x30};
  pool.submit(s0);
  pool.submit(s1);
  pool.submit(s2);

  // 编码线程同序出队，回收 1 槽后再入 1 帧验证无时间戳错位
  const int take0 = pool.take();
  CHECK(take0 == s0);
  CHECK(pub.PublishDirect(slots[take0].ts, 4, [&](unsigned char * dst, std::size_t) -> int {
    dst[0] = slots[take0].tag;
    return 1;
  }));
  CHECK(pub.last_ts.tv_nsec == 1000 && pub.last_payload[0] == 0x10);
  pool.recycle(take0);

  const int s3 = pool.try_acquire();
  CHECK(s3 == take0);
  slots[s3] = {t3, 0x40};
  pool.submit(s3);

  const int take1 = pool.take();
  CHECK(take1 == s1);
  CHECK(pub.PublishDirect(slots[take1].ts, 4, [&](unsigned char * dst, std::size_t) -> int {
    dst[0] = slots[take1].tag;
    return 1;
  }));
  CHECK(pub.last_ts.tv_nsec == 2000 && pub.last_payload[0] == 0x20);
  pool.recycle(take1);

  const int take2 = pool.take();
  CHECK(take2 == s2);
  CHECK(pub.PublishDirect(slots[take2].ts, 4, [&](unsigned char * dst, std::size_t) -> int {
    dst[0] = slots[take2].tag;
    return 1;
  }));
  CHECK(pub.last_ts.tv_nsec == 3000 && pub.last_payload[0] == 0x30);
  pool.recycle(take2);

  const int take3 = pool.take();
  CHECK(take3 == s3);
  CHECK(pub.PublishDirect(slots[take3].ts, 4, [&](unsigned char * dst, std::size_t) -> int {
    dst[0] = slots[take3].tag;
    return 1;
  }));
  CHECK(pub.last_ts.tv_nsec == 4000 && pub.last_payload[0] == 0x40);
  pool.recycle(take3);
  CHECK(pub.publish_count == 4);

  // 优雅停机语义：stop() 后在途待编槽不再被消费
  const int inflight = pool.try_acquire();
  CHECK(inflight >= 0);
  slots[inflight] = {{200, 999}, 0x55};
  pool.submit(inflight);
  pool.stop();
  CHECK(pool.take() == -1);
  CHECK(pub.publish_count == 4);
}

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::printf("用法: %s <hb_j5dev.json>\n", argv[0]);
    return 2;
  }

  test_expand_mask();
  test_filter_and_rank();
  test_topics();
  test_scan_port_ids(argv[1]);
  test_frame_gate();
  test_frame_pool();
  test_stamp_offset();
  test_intrinsics();
  test_image_pub_contract();
  test_raw_vic_pipeline();
  test_jpeg_three_slot_pool_and_ts_fifo();

  std::printf("eqm5_camera selftest: %d/%d 项通过\n", g_total - g_failed, g_total);
  return g_failed == 0 ? 0 : 1;
}
