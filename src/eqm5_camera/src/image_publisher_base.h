#pragma once
/*
 * 发布器公共接口：DDS / agnocast 两条传输路径共用（agnocast 见
 * agnocast_transport.hpp，EQM5_AGNOCAST=1 编译门控启用）。
 * 支持工作线程直接向发布器借出的最终输出消息缓冲写入（消除中间拷贝），
 * 同时保留 Publisher() 便捷入口供已有编码输出缓冲单次写入复用。
 */
#include <cstddef>
#include <cstring>
#include <ctime>
#include <functional>

namespace eqm5_camera
{

class IImagePub
{
public:
  using FillFn = std::function<int(unsigned char * dst, std::size_t capacity)>;

  virtual ~IImagePub() = default;

  /// 直接在发布器分配/借出的最终输出消息缓冲内写入图像数据并发布。
  /// @param st_time 采集时间戳
  /// @param alloc_bytes 目标消息 data 预分配字节数（须 > 0）
  /// @param fill_fn 写入回调，返回实际写入字节数（<= 0 或超界则取消发布）
  virtual bool PublishDirect(
    struct timespec st_time, std::size_t alloc_bytes, const FillFn & fill_fn) = 0;

  /// 兼容已有外部缓冲的便捷入口（内部通过 PublishDirect 单次写入最终消息）
  virtual bool Publisher(struct timespec st_time, const unsigned char * data, int data_len)
  {
    if (data == nullptr || data_len <= 0) {
      return false;
    }
    const std::size_t bytes = static_cast<std::size_t>(data_len);
    return PublishDirect(
      st_time, bytes, [data, bytes](unsigned char * dst, std::size_t) -> int {
        std::memcpy(dst, data, bytes);
        return static_cast<int>(bytes);
      });
  }
};

}  // namespace eqm5_camera
