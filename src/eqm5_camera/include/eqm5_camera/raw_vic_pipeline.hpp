#pragma once
/*
 * raw 链（rgb8）VIC 硬件转换模式选择、行步长拷贝与无反压入池调度纯逻辑。
 *
 * 本头文件保持零 ROS、零 Tegra（NvBufSurface）依赖，供 selftest 独立编译验证，
 * 并由 CMgrCameraRaw 直接复用（避免行为分叉）。
 */
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>

#include "frame_gate.hpp"
#include "frame_pool.hpp"

namespace eqm5_camera
{

/// raw 链图像转换模式（按探测优先级从高到低排列）
enum class RawConvertMode
{
  CpuFallback,  ///< VIC 不可用：采集线程 YUY2→I420 + 发布线程 I420→rgb8
  VicRgb,       ///< 首选：VIC YUYV→RGB（24-bit）+ 发布线程按行直拷 rgb8
  VicBgra,      ///< 自动降级：VIC YUYV→BGRA（32-bit）+ 发布线程 ARGBToRAW 剥离 Alpha 为 rgb8
};

/// 是否启用了 Orin VIC 硬件转换路径（决定是否可跳过 V4L2 CPU 映射）
inline bool uses_hardware_vic(RawConvertMode mode) noexcept
{
  return mode == RawConvertMode::VicRgb || mode == RawConvertMode::VicBgra;
}

/// 探测 raw 链 VIC 输出格式：优先尝试 24-bit RGB，不支持时自动降级为 BGRA，均失败回退 CPU
template <typename ProbeRgbFn, typename ProbeBgraFn>
inline RawConvertMode select_raw_convert_mode(ProbeRgbFn && probe_rgb, ProbeBgraFn && probe_bgra)
{
  if (probe_rgb()) {
    return RawConvertMode::VicRgb;
  }
  if (probe_bgra()) {
    return RawConvertMode::VicBgra;
  }
  return RawConvertMode::CpuFallback;
}

/// 将带行对齐填充（src_pitch >= width*3）的 24-bit RGB 表面逐行拷入紧致 rgb8 目标缓冲
inline bool copy_rgb24_with_pitch(
  const uint8_t * src, int src_pitch, uint8_t * dst, int width, int height) noexcept
{
  if (src == nullptr || dst == nullptr || width <= 0 || height <= 0) {
    return false;
  }
  const std::size_t row_bytes = static_cast<std::size_t>(width) * 3;
  if (src_pitch < 0 || static_cast<std::size_t>(src_pitch) < row_bytes) {
    return false;
  }
  const std::size_t stride = static_cast<std::size_t>(src_pitch);
  if (stride == row_bytes) {
    std::memcpy(dst, src, row_bytes * static_cast<std::size_t>(height));
    return true;
  }
  for (int row = 0; row < height; ++row) {
    std::memcpy(
      dst + static_cast<std::size_t>(row) * row_bytes,
      src + static_cast<std::size_t>(row) * stride,
      row_bytes);
  }
  return true;
}

/// raw 链采集回调单帧调度结果
enum class RawDispatchStatus
{
  GatedOut,      ///< FrameGate 限流跳过（未占槽、未触发转换）
  PoolFullDrop,  ///< 帧池已满丢弃本帧（不阻塞、不反压 V4L2）
  FillFailed,    ///< 槽位写入/VIC 转换失败（已自动归还空闲槽位）
  Submitted,     ///< 写入成功并已入就绪队列唤醒发布线程
};

/// 采集回调通用无反压调度：FrameGate 放行 → 取空闲槽 → 填槽（失败自动归还）→ 提交就绪队列
template <typename FillSlotFn>
inline RawDispatchStatus dispatch_raw_slot(
  FrameGate & gate, FramePool & pool, const struct timespec & ts, FillSlotFn && fill_slot)
{
  if (!gate.allow(ts)) {
    return RawDispatchStatus::GatedOut;
  }
  const int idx = pool.try_acquire();
  if (idx < 0) {
    return RawDispatchStatus::PoolFullDrop;
  }
  if (!fill_slot(idx)) {
    pool.recycle(idx);
    return RawDispatchStatus::FillFailed;
  }
  pool.submit(idx);
  return RawDispatchStatus::Submitted;
}

}  // namespace eqm5_camera
