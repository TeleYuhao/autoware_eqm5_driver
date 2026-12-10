/*
 * tztek_camera_node 独立进程可执行入口（保留独立运行形态，不依赖组件容器）。
 * 维持与下游 pointcloud_container 进程隔离，同时复用组件库内的 TztekCameraNode。
 */
#include <unistd.h>

#include <cstdio>
#include <exception>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "tztek_camera_node.hpp"

int main(int argc, char ** argv)
{
  // vendor SDK（libgeaccam）日志 printf 直写 stdout 且无级别开关（hb_pwm 触发
  // 线程每 100ms 一条等，实车终端刷屏不可用，2026-11-10 用户反馈）；rclcpp 日志
  // 走 stderr 不受影响。沉降后完整 SDK 日志在 /tmp/tztek_sdk.log 可查。
  freopen("/tmp/tztek_sdk.log", "a", stdout);

  rclcpp::init(argc, argv);
  eqm5_camera::apply_rt_prio_from_env();
  eqm5_camera::reset_power_once();

  std::shared_ptr<eqm5_camera::TztekCameraNode> node;
  try {
    node = std::make_shared<eqm5_camera::TztekCameraNode>(rclcpp::NodeOptions{});
  } catch (const std::exception & e) {
    fprintf(stderr, "eqm5_camera: 参数错误: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  if (!node->start_cameras()) {
    rclcpp::shutdown();
    return 1;
  }

  // rclcpp::spin 在独立线程驱动节点（发布器的旧 spin_some 随单节点化移除）
  std::thread spin_thread([node]() {rclcpp::spin(node);});

  while (rclcpp::ok()) {
    sleep(1);  // 旧版 sleep(10)；改 1s 以便 Ctrl+C / ros2 launch 退出更跟手
  }

  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  node.reset();  // 析构停采集/发布线程
  return 0;
}
