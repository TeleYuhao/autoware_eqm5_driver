#pragma once
/*
 * vanjee_points 发布器传输工厂：DDS（缺省）/ agnocast 双路径。
 *
 * 改造目标跳：vanjee_points（被 remap 为 /sensing/lidar/<n>/pointcloud_raw_ex，
 * 传感链 crop_box 的输入契约，~2-4MB × 10Hz × 4 路——全车仅剩的两处跨进程
 * DDS 拷贝之一，见票 08 2026-11-09 节）。其余三个发布器（aw_points/aw_points_ex/
 * pointcloud_raw，录包/转换版）不在此改造范围，恒走 DDS。
 *
 * 双轴开关（与 eqm5_camera/agnocast_transport.hpp、上游 wrapper 口径一致）：
 *   编译期：EQM5_AGNOCAST=ON（CMake option）→ 定义 EQM5_AGNOCAST_ENABLED
 *           并 find autoware_agnocast_wrapper——决定二进制里有没有 agnocast 路径
 *   运行期：环境变量 ENABLE_AGNOCAST=1——由 wrapper 的 use_agnocast() 在
 *           create_publisher 内部判定（本文件不重复读 env，运行时切换免费获得）
 *   门控关/环境未设 → 恒走 DDS，行为与历史逐位一致
 *
 * 为什么是 publish_direct 回调就地填充接口而非 allocate/publish 分离：agnocast loaned
 * 消息的智能指针（agnocast::UniquePtr，删除器释放回 shm 池）不能转换成
 * std::unique_ptr（release() 会丢删除器破坏池），消息生命周期必须留在发布器
 * 实现内部。调用方通过回调直接向目标消息填充元数据和字节区，DDS 路径仅分配一次
 * std::unique_ptr<PointCloud2> 并零拷贝移动发布，agnocast 路径直接在 shm loaned
 * 消息上就地写入，彻底消除先构造中间 PointCloud2 再整云拷贝的双重内存带宽开销。
 *
 * ⚠ agnocast 路径的消息填充禁止 move 赋值 data/fields——shm loaned 消息的
 *   vector 字段 move 会移交 CPU 堆指针，订阅端读到堆外地址。统一
 *   resize+memcpy（eqm5_camera 同款姿势）。
 *
 * ⚠ 改动编译门（EQM5_AGNOCAST）后必须 rm -rf build/nebula_vanjee——票 08
 *   实证：wrapper 导出变化不触发下游重新 configure。
 */
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#if defined(EQM5_AGNOCAST_ENABLED)
#include "autoware/agnocast_wrapper/publisher.hpp"
#endif

namespace nebula::ros
{

/// vanjee_points 发布器抽象：DDS / agnocast 两实现的同形接口
class PointCloudPublisher
{
public:
  using FillFn = std::function<void(sensor_msgs::msg::PointCloud2 &)>;

  virtual ~PointCloudPublisher() = default;
  virtual uint32_t get_subscription_count() const = 0;
  virtual uint32_t get_intra_process_subscription_count() const = 0;
  /// 是否存在活跃订阅者（跨进程 DDS 与同容器进程内订阅之和非零）
  bool has_subscribers() const
  {
    return get_subscription_count() > 0 || get_intra_process_subscription_count() > 0;
  }
  /// 直接向发布器分配/借用的目标消息就地填充并移动发布（单次分配、零整云拷贝）
  virtual bool publish_direct(const FillFn & fill_fn) = 0;
  /// 兼容接口：将已有消息复制到目标载体并发布
  bool publish_from(const sensor_msgs::msg::PointCloud2 & src)
  {
    return publish_direct([&src](sensor_msgs::msg::PointCloud2 & dst) { fill(dst, src); });
  }

protected:
  /// 用源消息填充目标（含 data 大数组的 resize+memcpy，禁 move 语义，见头注释）
  static void fill(
    sensor_msgs::msg::PointCloud2 & dst, const sensor_msgs::msg::PointCloud2 & src)
  {
    dst.header = src.header;
    dst.height = src.height;
    dst.width = src.width;
    dst.fields = src.fields;  // 字段元数据（~10 项 × 小结构），拷贝成本可忽略
    dst.point_step = src.point_step;
    dst.row_step = src.row_step;
    dst.is_bigendian = src.is_bigendian;
    dst.is_dense = src.is_dense;
    dst.data.resize(src.data.size());
    if (!src.data.empty()) {
      std::memcpy(dst.data.data(), src.data.data(), src.data.size());
    }
  }
};

namespace detail
{
/// DDS 实现：包装 rclcpp Publisher。publish(unique_ptr) 与改造前
/// publish(std::move(msg)) 同为 rclcpp 零拷贝 intra 兼容路径，语义逐位一致
class DdsPointCloudPublisher final : public PointCloudPublisher
{
public:
  DdsPointCloudPublisher(rclcpp::Node * node, const std::string & topic, const rclcpp::QoS & qos)
  : pub_{node->create_publisher<sensor_msgs::msg::PointCloud2>(topic, qos)}
  {
  }

  uint32_t get_subscription_count() const override
  {
    return static_cast<uint32_t>(pub_->get_subscription_count());
  }
  uint32_t get_intra_process_subscription_count() const override
  {
    return static_cast<uint32_t>(pub_->get_intra_process_subscription_count());
  }

  bool publish_direct(const FillFn & fill_fn) override
  {
    if (!fill_fn) {
      return false;
    }
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    fill_fn(*msg);
    pub_->publish(std::move(msg));
    return true;
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

#if defined(EQM5_AGNOCAST_ENABLED)
/// agnocast 实现：直接实例化 wrapper 的 AgnocastPublisher 类模板（模板在本侧
/// 展开，不经过 wrapper 库的 use_agnocast() 运行时门——当前 install 的 wrapper
/// 库编译时无 USE_AGNOCAST_ENABLED，其自由函数恒回退 DDS，见票 08 2026-11-09）。
/// 运行期开关由本文件工厂的 ENABLE_AGNOCAST env 判定承担（eqm5_camera 同款双轴）
class AgnocastPointCloudPublisher final : public PointCloudPublisher
{
public:
  AgnocastPointCloudPublisher(rclcpp::Node * node, const std::string & topic, const rclcpp::QoS & qos)
  {
    agnocast::PublisherOptions options;
    pub_ = std::make_shared<autoware::agnocast_wrapper::AgnocastPublisher<
      sensor_msgs::msg::PointCloud2>>(node, topic, qos, options);
  }

  uint32_t get_subscription_count() const override { return pub_->get_subscription_count(); }
  uint32_t get_intra_process_subscription_count() const override { return 0u; }

  bool publish_direct(const FillFn & fill_fn) override
  {
    if (!fill_fn) {
      return false;
    }
    auto msg = pub_->allocate_output_message_unique();  // shm loaned，就地填充
    if (!msg) {
      return false;
    }
    fill_fn(*msg);
    pub_->publish(std::move(msg));
    return true;
  }

private:
  typename autoware::agnocast_wrapper::AgnocastPublisher<
    sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};
#endif  // EQM5_AGNOCAST_ENABLED
}  // namespace detail

/// 本节点是否走 agnocast：编译门开 且 运行环境 ENABLE_AGNOCAST=1
/// （wrapper 库内 use_agnocast 因库编译无宏而恒假，运行时门在此自管）
inline bool agnocast_runtime_enabled()
{
#if defined(EQM5_AGNOCAST_ENABLED)
  const char * env = ::getenv("ENABLE_AGNOCAST");
  return env != nullptr && env[0] == '1';
#else
  return false;
#endif
}

/// vanjee_points 发布器工厂：编译门开 + env 开 → agnocast；否则 DDS（缺省）
inline std::unique_ptr<PointCloudPublisher> make_vanjee_points_publisher(
  rclcpp::Node * node, const std::string & topic, const rclcpp::QoS & qos)
{
#if defined(EQM5_AGNOCAST_ENABLED)
  if (agnocast_runtime_enabled()) {
    return std::make_unique<detail::AgnocastPointCloudPublisher>(node, topic, qos);
  }
#endif
  return std::make_unique<detail::DdsPointCloudPublisher>(node, topic, qos);
}

}  // namespace nebula::ros
