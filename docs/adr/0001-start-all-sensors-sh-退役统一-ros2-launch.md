# start_all_sensors.sh 退役，传感器启动统一走 ros2 launch

## 背景与决策

相机发布原是"手写 Makefile 交叉编译的 ros2_demo 二进制 + `tztek_camera.sh` 脚本拉起"，
全传感器启动依赖 `start_all_sensors.sh` 的 bash 编排（setsid/pidfile/pkill +
授时门时序）。2026-11 决定整体退役 bash 编排：

- 相机 ROS 2 发布重构为标准功能包 `src/eqm5_camera`（源码迁移，非包装二进制）；
- 一键启动编排落宿于既有 `src/eqm5_sensors_bringup`（2026-11-08 整合定版：为避免
  双入口，原方案新建 `eqm5_bringup` 包已退役并入）——`eqm5_all.launch.py`：INS 先启
  （`sync_host_clock:=true`）→ 授时门放行 → camera/lidar/radar/can 并发 include（同一门放行事件触发）；
  同包 `sensors_all.launch.xml` 保留为采集/录包场景（除相机/CAN，与 Autoware 栈互斥）；
- `start_all_sensors.sh` git rm；`tztek_camera.sh` 的 `ros2` 分支降级为薄壳
  （参数原样映射 launch 参数），其余 SDK 功能分支不动；
- 授时门语义从"start_all 内固定步骤"变为两处：bringup 内置步骤 +
  `camera.launch.py wait_gate:=true` 可选前置（单独起相机时用）。

## 被拒绝的替代方案

- **仅摘 camera、保留 start_all_sensors.sh 管其余组件**：用户明确要求统一
  `ros2 launch`，双入口（bash 编排 + launch）会随时间漂移（参数、门语义各改各的）。
- **tztek_camera.sh 彻底删除**：脚本还承载 demo/rtsp/parm/diag 等非 ROS2 的
  SDK 功能，且薄壳让旧命令与既有文档不失效。

## 后果（有意接受的变化）

- **INS 日志换路径**：授时门按文件监看步进/收敛行，bringup 把 INS 输出
  `tee` 到 `/tmp/eqm5_ins.log`（旧为 `sensor_logs/ins.log`）。
- **组件级日志目录 `sensor_logs/` 消失**：组件输出进 launch 统一日志
  （`~/.ros/log`）；录包/授时分析工具若依赖 `sensor_logs/ins.log` 需改用新路径。
- **`can0` 的 sudo 拉起不再自动**（旧脚本会 `sudo ip link set can0 up`）：
  bringup 前置条件是 can0 已配置 UP。
- **停止方式变化**：pidfile/setsid/pkill 换成 launch 进程树管理
  （Ctrl+C / systemd 单元），相机设备权限由
  `eqm5_camera/scripts/setup_env.sh` 一次性安装（udev + systemd oneshot）替代
  旧脚本每次启动的 sudo chmod/chown。
- **启动顺序纪律由 launch 结构保证**：bringup 中组件 include 挂在门进程
  退出事件上，绕过门单独起组件时需自行保证 INS 先行（或对相机用 `wait_gate`）。
- **tegrastats 资源留档随脚本退役丢失**（远端 44d700e 曾给旧脚本加 1Hz
  tegrastats 伪组件写 `sensor_logs/`）：如需恢复，做成独立 systemd 单元或
  launch ExecuteProcess，不回填 bash 编排。
