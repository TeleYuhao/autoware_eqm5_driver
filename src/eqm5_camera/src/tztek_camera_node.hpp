#pragma once
/*
 * TztekCameraNode 组件声明与独立入口共用辅助接口。
 * 组件化注册与独立可执行入口（tztek_camera_node）共用此节点类，
 * 保持与下游 pointcloud_container 进程隔离。
 */
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mgr_camera.h"
#include "rclcpp/rclcpp.hpp"

namespace eqm5_camera
{

/// 按环境变量 EQM5_CAMERA_RT_PRIO=1..99 显式恢复主线程 SCHED_RR（未设则维持 SCHED_OTHER）
void apply_rt_prio_from_env();

/// 仅执行一次解串器电源复位时序（线程安全幂等，独立进程与组件模式共用）
void reset_power_once();

class TztekCameraNode : public rclcpp::Node
{
public:
  explicit TztekCameraNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~TztekCameraNode() override;

  /*
   * 启动相机：电源就绪 → 掩码展开 → 配置端口过滤 → hb_vin_init → 逐路建链 → 开始采集。
   * 幂等：独立入口在 spin 前直接调用；组件模式由一次性定时器在 executor 首次轮询时触发。
   * 返回 false 表示硬件初始化失败。
   */
  bool start_cameras();

private:
  static std::vector<int> load_port_ids(const std::string & path);

  int mask_ = 223;
  int fps_cap_ = 10;
  std::string format_ = "jpeg";
  std::string config_path_;
  bool qos_reliable_ = true;
  int qos_depth_ = 2;
  int64_t stamp_offset_param_ns_ = 0;
  CameraChainConfig cfg_;
  bool started_ = false;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  std::vector<std::shared_ptr<CCameraMgr>> cams_;
};

}  // namespace eqm5_camera
