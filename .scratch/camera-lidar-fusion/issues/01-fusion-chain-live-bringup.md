# 01 相机-雷达融合链实车打通（交接文档 2026-11-24）

Status: ready-for-agent

**一句话现状**：融合链（roi_cluster_fusion）端到端起得来，相机身份、内外参、时间对齐、DDS 配置
四类问题已查实并纠正；**标签写入尚未在实车验证成功**——不是链路 bug，是当前测试场地里没有
"既被相机检出、又独立成簇"的目标（见 §3）。`use_camera_lidar_fusion` 默认值**仍是 false，未翻转，
两仓库改动均未提交**（原授权是"全绿后改+提交"，未全绿）。

目标与已定决策（承接本会话已批准的计划）：
- BEVFusion 判死：预训练权重对应 nuScenes 6 路环视布局，本车是 4 环视 + 2 前视 + 1 后视，布局失配。
- 走 roi_cluster_fusion（yolox 2D + 激光簇几何投影），对布局无假设；图像走**压缩链**（jpeg）。
- 前环视鱼眼 camera_03 **暂不入链**（见 §2）。
- `eqm5_all_rgb8.launch.py` 是独立产物（通用 rgb8 变体），与本链无关。

## 1. 已查实的事实

### 1.1 相机身份：七路话题全部挂着别人的内外参（根因之一）

话题号 = 端口序，**不等于**标定档案号（吉ADZ7223_标定结果与验证_v1_20260108）。用户 2026-11-24
实车确认，并用"实时拼接点云按此对应关系投影到各路实拍帧"验证（证据图：
`~/bench/eqm5_fusion_live_evidence_20261124/`：montage_plain.jpg 七路标注拼图，
overlay_camera_07/05/03.jpg 近点贴合车身/围栏/路缘）。

| 话题 | 实际身份 | 标定档案 | 型号 / 模型 |
|---|---|---|---|
| camera_01 | 右环视 | Camera7 | H190XA 鱼眼 equidistant(4) |
| camera_02 | 后视 | Camera3 | H120UA rational_polynomial(8) |
| camera_03 | 前环视 | Camera4 | H190XA 鱼眼 equidistant(4) |
| camera_04 | 左环视 | Camera6 | H190XA 鱼眼 |
| camera_05 | **前视 30°** | Camera1 | H30X rational_polynomial(8) |
| camera_06 | 后环视 | Camera5 | H190XA 鱼眼 |
| camera_07 | **前视 120°** | Camera2 | H120UA rational_polynomial(8) |

七路均为 1920×1080。**前向三台 = camera_05 / camera_07 / camera_03**；历史配置里的
"01/02/04 = 前向三台"是按档案序的未核假设。

### 1.2 image_geometry（容器内 3.2.1，实测，基准 = OpenCV projectPoints，工具 test_ig.cpp）

- `rational_polynomial`(8 参数)：逐点误差 **0.0 px** → 前视 05/07 投影模型没问题。
- `equidistant`(4 参数)：不支持，误差达 **483 px**。
- fixer 现行"鱼眼当零畸变针孔"：±20° 内 2px，±40° 约 25px，±60° 达 160px+（原注释"损失极小"只在光轴附近成立）。
  且该投影方案只在针孔可见窗（约 ±61.7°×±46.2°）内有效。

### 1.3 实车台架（2026-11-24 13:19，`~/bench/bench_fusion_live.sh start`）

自证通过：fork `autoware_launch`/`autoware_perception_launch` 生效、生产 `CYCLONEDDS_URI` 已进栈进程
`/proc/<pid>/environ`、外参重排生效（camera_07 平移 [1.876, 0.034, 1.255]）、解压器 = 2、2 路投影器
33s 初始化完成、`constructor threw`=0、`Fail to preprocess`=0。

| 项 | 实测 |
|---|---|
| rois0 / rois1（camera_07 / camera_05） | 10.0~10.2 Hz，间隔稳定 100ms |
| concatenated/pointcloud / pointcloud_info | 5.4 / 6.1 Hz |
| clustering/clusters / centerpoint objects | 5.8 / 5.5 Hz |
| 融合簇输出 / tracking/objects | 5.0 / 9.8 Hz |
| ROI 相对簇的戳偏移（最近邻中位） | rois0 **+19.7ms**，rois1 **+2.4ms**（≈0） |
| 标签写入 | **0 / 14079 簇**（lanelet 滤波后目标 0/3097） |
| 负载 | load 42.8；容器 CPU us 33.7 / sy 36.6 / idle 21.2（12 核） |
| INS | 89.7fps，63B 坏帧累计 771，`sync_steps=17`（会话内主机钟被步进 17 次） |

## 2. 标签 = 0 的原因（当前场景，已用数据坐实）

- 2D 检出正常：camera_07 检出 1 辆 CAR（0.92，框 x4 y397 w828 h414，即左前方白车）；camera_05 检出 1 辆 CAR（0.85）。
- 该白车**不是独立激光簇**：它与围栏/植被被欧氏聚成一个约 15m×16m、4500 点的巨簇（base_link 下
  x[−3.3,12.2] y[−9.2,6.8]）。复算（assoc_eval，与节点同规则）：巨簇投影框 (220,267,1476×518)，
  与白车框 **IoU 0.27 < 0.65**，且框面积是图像框 2.2 倍 → containment 不过。camera_05 同理（IoU 0.17）。
  落在车框内的其余簇只有 10~30px 碎块。**上游门限在正确地拒绝"把整片背景标成一辆车"。**
- 点没丢在滤波：白车盒内点数 拼接 22,033 → 预处理 1,157 → 地面分割后 1,161 → 地图滤波后 1,147。
- 两路相机在此场景各只检出 1 个目标 → 当前画面没有可融合对象。**要验证标签写入，必须有独立目标。**
- 未验证：上游 IoU 0.65 + containment 在本车激光密度下对独立目标是否可达（无数据）。

## 3. 环境与负载（影响面超出本任务，需车辆侧判断）

- **`[pr/ttyAMA0]` 内核线程占 ~95% CPU**（开机 4h17m 累计 110 分钟）。`/proc/consoles` 显示 ttyAMA0 为
  启用的串口控制台，`/proc/sys/kernel/printk` 首值 = **15**（debug 级都往串口刷）。非 root 读不了
  dmesg，不知在刷什么。改它需 sudo，未动。
- gnome-shell ~46%；socket_can_receiver ~38%（毫米波，空转告警）——台架里毫米波已改为可选（`RADAR=1`）。
- 融合链自身约 120% CPU（2 解压器 50 + 2 yolox 40 + bytetrack 17 + 融合 8 + fixer 7），不是负载大头。
- **source 链陷阱**：`/home/autoware/install/setup.bash` 内部链 = humble → driver → **description** →
  algorithm → autoware 自己，所以只要 source 过它，fork 的 `autoware_launch` / `autoware_perception_launch`
  就被遮蔽（实测 6 种顺序）。正确链 = 只 source humble + `/home/eqm5/description/install/setup.bash`。
  **`~/bench/` 下 11 个现有脚本 source 了它**（meter_budget、bench_fullstack_053、l1_*、bench_ab_v27、
  bench_pin_24、bench_bottleneck_110、dual_v2、meter_resources、meter_nsys）→ 对历史台架结论的影响待评估。
  `autoware_perception_config` 只有 launcher 树有，融合参数文件必须改 launcher 树那份。
- INS 满载下 fps 下滑、坏帧增长、主机钟多次步进——未深究。

## 4. 已落地的改动（全部未提交）

驱动仓 `/home/nvidia/eqm5_driver/official_driver`：
- `src/eqm5_camera/include/eqm5_camera/camera_intrinsics.h`：行按话题重排（七路与 git 旧行、标定 yaml 三方逐数一致）。
- `src/eqm5_camera/selftest/test_camera_pure.cpp`：新增行序守卫（变异自证通过）；`bash src/eqm5_camera/selftest.sh` exit 0。
- 相机驱动已在车机容器内重编（真实二进制 mtime 2026-11-24 04:56 UTC），实车启动日志逐路 fx/model 正确。
- `src/eqm5_sensors_bringup/launch/eqm5_all_rgb8.launch.py`（本会话早先新增，独立产物）。
- 非本人、勿动：`AGENTS.md`、`rosbag_record.sh`、`src/eqm5_camera/CMakeLists.txt`、ins570d 的 `.zcode` 日志是会话前就有的未提交改动。

description 仓 `/home/nvidia/autoware_eqm5/eqm5_description`：
- `src/autoware_launch/autoware_launch/launch/components/component_perception.launch.xml`：融合组槽位 0 ← camera_07、
  槽位 1 ← camera_05，`number_of_cameras=2`，include fixer launch（cams 参数）。
- `src/autoware_launch/autoware_universe_launch/autoware_perception_config/config/object_recognition/detection/image_projection_based_fusion/fusion_common.param.yaml`。
- `src/eqm5_sensor_kit_launch/eqm5_sensor_kit_description/config/sensor_kit_calibration.yaml`：相机外参按话题重排。
- `tools/eqm5_camera_info_fixer.launch.py`（新增）、`tools/eqm5_camera_info_fixer.py`（默认相机、注释更正）。
- 非本人、勿动：`README.md`、`cuda_concatenate_and_time_sync_node.param.yaml`、`tools/eqm5_meter_probe.py`、`.scratch/*`。

launcher 仓 `/home/nvidia/autoware/src/launcher/autoware_launch`（运行时生效的那份）：
- `.../image_projection_based_fusion/fusion_common.param.yaml`（与 fork 逐字节一致）。
- `roi_cluster_fusion.param.yaml` 两树均已还原为上游值（撤回了本会话中期无依据的 IoU 0.2 / containment=false / iou_x）。

`fusion_common` 现值：`rois_timestamp_offsets [0.0,0.0]`、`point_project_to_unrectified_image [true,true]`、
`approximate_camera_projection [true,true]`、`matching_strategy.rois_timestamp_noise_window [0.06,0.06]`（type 仍 advanced）。

台架与工具（`~/bench/`）：
- `bench_fusion_live.sh`：`start | check | stop`，含前置断言与各层自证。
- `eqm5_fusion_live_in/`：`stop_stack.sh`（保留 INS）、`stop_all.sh`（连 INS）、`run_layer.sh`、`probe.sh`
  （hz / echo1 / fx1 / envuri）、`stamp_diag.py`、`label_stats.py`、`stage_count.py`、`assoc_capture.py` + `assoc_eval.py`
  （离线复算节点几何判定）、`overlay_check.py` + `capture_overlay.py` + `dump_frame.py`、`test_ig.cpp`。

## 5. 明天从这里开始

当前车内状态：**本会话起的进程已全部停掉（含 INS），残留 ROS 进程 0**；INS 日志路径 `/tmp/bench_fusion_live/ins.log`。

1. 起 INS → `bash ~/bench/bench_fusion_live.sh start`（默认不带毫米波）。
   ```bash
   docker exec -d autoware-eqm5 bash -c 'source /opt/ros/humble/setup.bash && source /home/eqm5/description/install/setup.bash && bash -lc "ros2 launch eqm5_ins570d ins570d.launch.py serial_port:=/dev/ttysWK1 baudrate:=115200 sync_host_clock:=true 2>&1 | tee /tmp/bench_fusion_live/ins.log"'
   ```
2. 确认两条"驱动内参行序"自证为 OK。**该检查首跑误报过 FAIL（按子串匹配科学计数法输出）**，已改为浮点相对容差
   （probe.sh fx1），直接调用验证正例得 1；**改后尚未整跑台架，反例（传错值应 FAIL）也未验**——我在临时测试里经
   shell 变量调用时六个用例全得 0，原因未查清（跟踪版报 `bash: bash: cannot execute binary file`，是测试写法问题）。
   台架里的 `fx()` 走的是直接调用形式。
3. **需要人配合**：在 camera_07 视野内、车前 5~15 m、离围栏/车辆/植被 ≥3 m 处放一个独立目标（人 / 锥桶），
   或把车挪到空旷路面 → `bash ~/bench/bench_fusion_live.sh check`（约 1.5 分钟）→ 看"标签写入"。
4. 若仍是 0：`assoc_capture.py` + `assoc_eval.py` 看该目标的 IoU / containment 实际分布，**按证据**再定门限
   （capture 需 ROS 环境；eval 需系统 numpy 1.21 + cv2：`docker exec -e PYTHONNOUSERSITE=1 autoware-eqm5 python3 -s`，
   并把 `/usr/local` 开头的 sys.path 去掉）。也可临时开 `fusion_common` 的 `debug_mode`。
5. 不依赖实车的验证：回放 bag `eqm5_20261104_160154`（真实道路）。前提是给 fixer 加"按表覆盖 K/D"模式
   （bag 里的 camera_info 是旧表的错值）。原计划的回放台架 `bench_fusion_roi.sh` **未做**。
6. 标签验证通过后才做原计划 Phase 2：两处 `use_camera_lidar_fusion` 默认值回 true + 提交 + AGENTS/README 对账。

遗留清单：
- 鱼眼 camera_03 入链：需有理多项式拟合或图像去畸变（image_geometry 不认 equidistant）。
- **前视两路镜头起雾**（camera_05 尤其严重，画面发灰）→ 影响 2D 检出，需擦/除雾。
- TLR 配置引用 `camera_01`（实际是右环视），30° 前视现在是 `camera_05`——未改（TLR 另有阻塞项）。
- 驱动 README / AGENTS.md / GLOSSARY 里 camera_0N 身份的表述尚未对账。
- `~/bench` 11 个脚本的 source 链问题、`pr/ttyAMA0`、INS 步进。

## 6. 坑（本会话踩过，别再踩）

- **启动 launch 时清空 `CYCLONEDDS_URI`**：我早先把"CLI 诊断清空 URI"的习惯带进了栈/相机/雷达/TF 的启动命令，
  整机跑在默认 DDS 配置上（concat 4.5Hz、load 50+）。生产 URI 必须在所有 source 之后 export，并查进程环境自证。
- **两流各取末条戳相减 ≠ 偏移**：10Hz 相机流对 3.5Hz 簇流得到的是相位差（曾据此写入 +471/+277/+434ms 并放宽窗口，
  已全部撤回）。用最近邻配对的中位数。
- **source 链**（见 §3）。
- **内嵌 `bash -c` 里带 pkill 模式会自杀**（本会话中过一次，exit 137）；清场一律走文件脚本。
- **并行 Read 多张图，结果顺序不可靠**：曾把 03/06 画面张冠李戴。用带标注的拼图。
- **`lookupTransform(target, source)` 返回的是 source 在 target 下的位姿**：离线工具里把参数顺序写反过一次，
  得出过"没有簇落在白车上"的错误结论（已撤回）。叠加图用的是正确口径。
- `ros2 topic echo` 输出可能是 numpy 风格科学计数法、只有 9 位有效数字——别按子串匹配。
- 拼接云有某物体的点 ≠ 聚类输出里有它的簇（本例：被并进背景巨簇）。
- XML launch 前端不支持 `<execute_process>`；多余 `<arg>` 传给 include 是静默忽略，不会报错。
- numpy 2 环境存的 pickle 在 numpy 1.21 下读不了；容器里 `import cv2` 需绕开 `/usr/local` 的 numpy 2。

## Comments
