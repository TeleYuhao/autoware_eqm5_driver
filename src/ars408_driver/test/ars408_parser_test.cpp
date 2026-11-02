// ARS408 官方解析器（pe_ars408_ros，vendored 自 tier4/ars408_driver）合成帧自测。
// 测试向量移植自旧驱动 eqm5_ars408 test/decoder_test.cpp（手算值，位表达式
// 已按大陆官方 ars_40X 交叉校验过），字段口径换成本解析器的 RadarObject。
// 另含本仓库四处本地改动的回归用例（见 src/ars408_driver.cpp 文件头说明）。
// 无 ROS 依赖，g++ 直编运行，退出码即结果。

#include <cassert>
#include <cmath>
#include <cstdio>

#include <sstream>  // ars408_object.hpp 的 ToString 用（上游少包含，此处先行）
#include <string>
#include <unordered_map>
#include <vector>

#include "ars408_ros/ars408_driver.hpp"

using ars408::Ars408Driver;
using ObjMap = std::unordered_map<uint8_t, ars408::RadarObject>;

static std::vector<ObjMap> g_published;

static void reset_sink()
{
  g_published.clear();
}

// 注册回调并把每次发布存进 g_published
static void bind(Ars408Driver & drv)
{
  drv.RegisterDetectedObjectsCallback(
    [](const ObjMap & objs) { g_published.push_back(objs); }, false);
}

static std::array<uint8_t, 8> D(const uint8_t (&b)[8])
{
  return {b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]};
}

static bool near(double a, double b) { return std::fabs(a - b) < 1e-4; }

int main()
{
  // 0x201 状态帧：bit5=SendExtInfo bit4=SendQuality bit3-2=OutputType(01=OBJECTS)
  const auto state_plain = D({0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00});  // 都不发
  const auto state_quality = D({0x00, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00});  // +Quality
  const auto state_ext = D({0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00});      // +ExtInfo

  // ---- A: 0x60B 全零数据（除 id/rcs）：各物理量 = offset 最小值 ----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    drv.Parse(0x201, state_plain, 8);
    const auto status = D({0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    const auto general = D({0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2A});
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, general, 8);
    assert(g_published.empty());  // 周期未完成不发布
    drv.Parse(0x60A, status, 8);
    assert(g_published.size() == 1);
    const auto & o = g_published[0].at(5);
    assert(near(o.distance_long_x, -500.0));
    assert(near(o.distance_lat_y, -204.6));
    assert(near(o.speed_long_x, -128.0));
    assert(near(o.speed_lat_y, -64.0));
    assert(near(o.rcs, -64.0 + 0.5 * 0x2A));
    assert(o.dynamic_property == ars408::Obj_1_General::MOVING);
    assert(o.id == 5);
  }

  // ---- B: 0x60B 非零位组合（手算注释同旧驱动 decoder_test.cpp）----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    drv.Parse(0x201, state_plain, 8);
    const auto status = D({0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    const auto general = D({0x05, 0x08, 0x10, 0x01, 0x02, 0xC0, 0x7C, 0x00});
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, general, 8);
    drv.Parse(0x60A, status, 8);
    const auto & o = g_published.at(0).at(5);
    // distLong raw = 258 → -500 + 0.2*258；distLat raw = 1 → -204.6 + 0.2
    assert(near(o.distance_long_x, -500.0 + 0.2 * 258));
    assert(near(o.distance_lat_y, -204.6 + 0.2 * 1));
    // vrelLong raw = 11 → -128 + 0.25*11；vrelLat raw = 3 → -64 + 0.25*3
    assert(near(o.speed_long_x, -128.0 + 0.25 * 11));
    assert(near(o.speed_lat_y, -64.0 + 0.25 * 3));
    // dynProp = 4（CROSSING_RIGHT，与旧驱动的档位值一致）
    assert(o.dynamic_property == ars408::Obj_1_General::CROSSING_RIGHT);
    assert(near(o.rcs, -64.0));
  }

  // ---- C: 未收 0x201 状态帧则不发布（官方门控，上车排查要点）----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    const auto status = D({0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60A, status, 8);
    assert(g_published.empty());
    // 补上状态帧后同样序列即可发布
    drv.Parse(0x201, state_plain, 8);
    ars408::RadarState st;
    assert(drv.GetCurrentRadarState(st));
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60A, status, 8);
    assert(g_published.size() == 1);
  }

  // ---- D: 0x60C 质量（存在概率，SendQuality=1 时计入完整性判据）----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    drv.Parse(0x201, state_quality, 8);
    const auto status = D({0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    // 负例：SendQuality=1 但周期内缺质量帧 → 判据不满足，不发布
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60A, status, 8);
    assert(g_published.empty());
    // 正例：同一配置下质量帧补齐（prob 位域 0x24 → (0x24&0x1C)>>2 = 1 → 0.25）
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60C, D({0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x00}), 8);
    drv.Parse(0x60A, status, 8);
    assert(g_published.size() == 1);
    assert(near(g_published[0].at(5).probability_existence, 0.25));
    // 档位拉满：0x1C → 7 → 1.0（发布后 map 已清空，需重走完整周期）
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60C, D({0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1C, 0x00}), 8);
    drv.Parse(0x60A, status, 8);
    assert(g_published.size() == 2);
    assert(near(g_published[1].at(5).probability_existence, 1.0));
  }

  // ---- E: 0x60D 扩展（分类/朝向/加速度/尺寸，SendExtInfo=1 时计入判据）----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    drv.Parse(0x201, state_ext, 8);
    const auto status = D({0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    const auto general = D({0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    // b2=0x40(bit7) → areLong raw=2；b3=0x05 → 分类 5；b5=0x80(bit8) → 朝向 raw=2
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, general, 8);
    drv.Parse(0x60D, D({0x05, 0x00, 0x40, 0x05, 0x00, 0x80, 0x0A, 0x0D}), 8);
    drv.Parse(0x60A, status, 8);
    const auto & o = g_published.at(0).at(5);
    assert(o.object_class == ars408::Obj_3_Extended::BICYCLE);
    assert(near(o.orientation_angle, -180.0 + 0.4 * 2));
    assert(near(o.rel_acceleration_long_x, -10.0 + 0.01 * 2));
    assert(near(o.rel_acceleration_lat_y, -2.5));
    assert(near(o.length, 0.2 * 0x0A));
    assert(near(o.width, 0.2 * 0x0D));
    // 加速度跨字节拉满回归（对齐旧驱动 2026-10-15 修正向量）：
    // areLong raw = (0xFF)<<3 | 7 = 2047；areLat raw = 31<<4 | 15 = 511；分类回到 0
    drv.Parse(0x60A, status, 8);
    drv.Parse(0x60B, general, 8);
    drv.Parse(0x60D, D({0x05, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00}), 8);
    drv.Parse(0x60A, status, 8);
    const auto & o2 = g_published.at(1).at(5);
    assert(near(o2.rel_acceleration_long_x, -10.0 + 0.01 * 2047));
    assert(near(o2.rel_acceleration_lat_y, -2.5 + 0.01 * 511));
    assert(o2.object_class == ars408::Obj_3_Extended::POINT);  // d3 bits1-3 = 0
  }

  // ---- F: 相邻两周期目标数不同（1 → 2 → 1）都应发布（改动 3 回归）----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    drv.Parse(0x201, state_plain, 8);
    drv.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60A, D({0x02, 0, 0, 0, 0, 0, 0, 0}), 8);  // 新数量帧=2
    assert(g_published.size() == 1 && g_published[0].size() == 1);
    drv.Parse(0x60B, D({0x06, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60B, D({0x07, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);  // 新数量帧=1
    assert(g_published.size() == 2 && g_published[1].size() == 2);
  }

  // ---- G: DLC 容差（改动 4）：0x60A 按 4 字节或 8 字节填充都能解析 ----
  {
    Ars408Driver drv;
    bind(drv);
    reset_sink();
    drv.Parse(0x201, state_plain, 8);
    drv.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 4);  // 手册长度 4
    drv.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);  // 实车常见填充到 8
    assert(g_published.size() == 1);
    // 低于手册长度则整帧拒绝：dlc=3 的数量帧不更新状态（全新实例只喂 dlc=3）
    Ars408Driver drv2;
    bind(drv2);
    reset_sink();
    drv2.Parse(0x201, state_plain, 8);
    drv2.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 3);  // 拒绝
    drv2.Parse(0x60B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    drv2.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 3);  // 拒绝
    assert(g_published.empty());  // 数量帧从未生效 → N 恒 0 ≠ 已收 1 → 判据不满足
  }

  // ---- H: id_base=0x610 的实例收 0x61x、忽略 0x60x（改动 2 回归）----
  {
    Ars408Driver rear;
    rear.SetCanIdBase(0x610);
    bind(rear);
    reset_sink();
    rear.Parse(0x201, state_plain, 8);
    rear.Parse(0x61A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);
    rear.Parse(0x61B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);
    rear.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);  // 前向帧，忽略
    rear.Parse(0x61A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);
    assert(g_published.size() == 1 && g_published[0].count(5) == 1);
    // 前向实例（默认 0x600）忽略 0x61x 与 cluster 0x601：
    // 声明 1 目标的周期里只喂后向帧/cluster/一条前向 0x60B → 发布结果只含前向目标
    Ars408Driver front;
    bind(front);
    reset_sink();
    front.Parse(0x201, state_plain, 8);
    front.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);
    front.Parse(0x61B, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);  // 后向帧
    front.Parse(0x601, D({0x05, 0, 0, 0, 0, 0, 0, 0}), 8);  // cluster
    front.Parse(0x60B, D({0x09, 0, 0, 0, 0, 0, 0, 0}), 8);  // 前向目标
    front.Parse(0x60A, D({0x01, 0, 0, 0, 0, 0, 0, 0}), 8);
    assert(g_published.size() == 1);
    assert(g_published[0].size() == 1 && g_published[0].count(9) == 1);
  }

  std::printf("ars408 parser selftest: 8 组断言全部通过（官方解析器 + 本地改动回归）\n");
  return 0;
}
