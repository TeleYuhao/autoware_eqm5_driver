# 15: 全栈回放传感链发射异常——LoadComposableNodes 并发竞争（v5-v9 五轮复现）

**Status:** ready-for-agent（不阻塞主线：裁剪栈规避已验证；阻塞"全栈回放作为测量环境"）

**现象（v5-v9 五轮稳定复现）：**
- `eqm5_vehicle_launch autoware_eqm5.launch.xml` 全栈回放中，传感链只有
  **3 个节点加载**（/sensing/lidar/front/crop_box_filter_self +
  crop_box_filter_mirror + concatenate_data）——应为 13 个
  （四路 crop×2/ring_outlier + concat）
- **同批文件逐层直启全部正常**（2026-11-06 晨二分实证）：
  - lidar.launch.xml 直启（launch_driver:=false）= **13/13 ✓**
  - pointcloud_preprocessor.launch.py 直启 = **17/17 ✓**（含修复后
    4 个畸变校正器）
  - sensing.launch.xml 直启 = **13/13 ✓**
  - tier4_sensing_component.launch.xml 直启 = **13/13 ✓**
- 直启与全栈的差异 = include/参数流**逐层等价**（静态比对无门控），
  异常只在**全栈并发**（其余 planning/control/localization/system/map
  同时发射）时出现——指向 **LoadComposableNodes 竞争/时序**：
  - container 装载服务在多路并发 load_node 请求下的响应丢失
  - 全局参数加载 / perception 同容器并发装载与传感装载的竞争
  - OpaqueFunction 内 ParameterFile 解析与 container 就绪的时序

**证据文件：** e1-v8-lidar-chain-findings.md（隔离记录）+
dual_compare_20261106_051743（双链对照运行，其中 CPU 链全栈模式
同样只有 3 节点在册）

**影响面：**
- 仅回放环境——**真车单栈运行不受影响**（11-04 bag 录制时感知链
  完整工作；concat 4-10% 丢批是另一已知问题票 05/06）
- 裁剪栈规避已验证：v9c（感知+传感裁剪栈）传感链 108 节点全载、
  concatenated 3.89Hz ✓
- 阻塞：全栈回放作为优化 A/B 测量环境的可用性（L1/L2-lite 分层
  回放已替代，见 e1-v8-lidar-chain-findings.md 方法论节）

**排查计划（接管者用）：**
1. 全栈启动 + 容器内 `ros2 control list` 类内省（container 的
   _container/load_node 服务端日志）——确认 13 个 load_node 请求
   是否发出、哪些被静默丢弃
2. 对照实验：全栈但 `launch_perception:=false`（只传感）→ 发射
   是否恢复 13？→ 竞争源是否 perception 并发装载
3. 若确认竞争：sensing 装载延后/分批（launch 事件 sequencing）或
   升 launch_ros 层面 issue（附五轮复现证据）

**Blocked by:** 无（不阻塞主线；接管自由）

## Comments

**2026-11-06 立项：** 从 e1-v8-lidar-chain-findings.md 的隔离记录落成
正式票据。五轮复现、直启对照、裁剪栈规避三要素齐备。注意：v7 数据
因孤儿栈污染作废（见同票），复现统计以 v5/v6/v8/v9 四轮为准。
