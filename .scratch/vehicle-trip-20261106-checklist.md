# 上车批次清单（2026-11-06）

**目的：** 一趟车解决 5 个挂起项 + 2 个根治候选的摸底。预计 2-3 小时。
**安全：** 常规上车安全员制度；改动均为验证/读文件类，无控制链路变更。

## 1. 7 路映射 + TL 接线破案（5 分钟，解锁 R1/m3-04）
```bash
cat /etc/configure-camera/cam_cfg.ini
# 记录: 每路 [cameraN_M] 的 position/deserializer/sensor
# 对照: TL 是 v3~v4(camera_04) 还是 v1(camera_01)
```
若路径不存在（jp6.2 固件差异），备选：`systemctl status jetson-cam-cfg.service`
+ `find / -name "cam_cfg.ini" 2>/dev/null`

## 2. 10Hz 生效验证（票 03 闭环，20 分钟）
```bash
sudo -v && tztek_camera.sh init        # 触发配置生效
# 官方工具直读帧率(不依赖 SDK):
sudo tztek-jetson-tool-camera-no-show 0 1920 1080   # 应显示 10.00 fps
```
注意：若相机无数据（黑屏），按手册 Q1 判别——触发异常 = 无数据而非低帧率。

## 3. tegrastats 负载基线（票 01 闭环，随整栈运行采集）
```bash
start_all_sensors.sh   # 或既有整栈流程, tegrastats 组件已内置自动启动
# 跑 20-30 分钟正常行驶, 回收 sensor_logs/tegra_*.log
```
产出回填：票 02（voxel 决策）、票 07（TL 降速收益定级）。

## 4. INS 授时复测（票 06，随 #3 同一趟）
- 看启动日志 `gps_stamp_fallback` 增长率（对比 11-04 的 90% 与 10 月基线 0%）
- 顺带摸底根治候选：`sudo tztek-jetson-tool-cpld-get-info-510jx0`（CPLD 版本）
- 查 INS 的 PPS/GPRMC 物理线是否已接到域控 D1/J2 引脚（INS→CPLD 授时拓扑的前置）

## 5. engage 全链验收（30 分钟，安全员在位）
按 `src/eqm5_vehicle_interface/README.md` M3 验收清单执行：
- control_mode 服务切换 AUTONOMOUS/MANUAL
- /vehicle/status/control_mode 10Hz 心跳
- 紧急通道不受门控验证

## 6. 数据回收（回办公室后）
- 全部日志/log 拷回；cam_cfg.ini 内容记录到 R1/m3-04 票据
- 基线数据回填票 02/06/07 + 优化报告 §2.4

## ③ 破案结果（2026-11-06 06:50 本机完成，无需出车）

**7 路映射权威 = camera_drive/cfg/hb_j5dev.json port 表**：
- 7 路全配置：port_0/1/2/3/4/6/7（port_5 空），传感器 **ovx3cstd**（豪威 OX3C，
  非 imx185——内核探针名是 DT 模板假象；亦非 cam_cfg.ini 的 ar0231——
  该文件是出厂模板且 jetson-cam-cfg.service inactive 未参与）
- **fps=10 已在 SDK 配置层全表生效**（与 trig_fps 编辑互证）
- SDK 编号：camera_%02d = 通道号+1（camera_publish.cpp:118）→ 按端口序
  camera_04=port_3、camera_02=port_1、camera_01=port_0
- **TL 接线判定**：overlay 的 TL=camera_04+02 与端口序自洽；最终以出图
  实景终验（保留在上车清单）
- cam_cfg.ini/jetson-cam-cfg.service 结论：出厂模板+未参与，排除
## ① DDS 合并（2026-11-06 07:00 本机已完成）

- 生产 cyclonedds.xml 已合并 FragmentSize 32kB + WhcHigh 8MB + eno1
  presence_required=false（备份 cyclonedds.xml.bak-20261106，校验 0 错误行）
- 生效于下次栈启动；回滚 = cp 备份回原文件
- 台架 A/B 依据：票 10（饿死 10→0、cyclic 长尾 24×）

## 出车执行卡（命令序列）

**出发前（安全员在位）**
```bash
sudo -v                                    # 缓存凭据(供 tztek_camera.sh)
bash start_all_sensors.sh                  # 全传感器 + tegrastats 自动采集
ls -la sensor_logs/tegra_*.log | tail -1   # 确认采集文件在增长
```
**行驶 20-30 分钟正常道路**（tegrastats 全程自动）

**停车顺带项**
```bash
sudo tztek_camera.sh init                  # 10Hz 触发生效
sudo tztek-jetson-tool-camera-no-show 0 1920 1080   # 直读帧率, 应显示 10.00 fps
# INS 授时: 看 sensor_logs 里 ins 链路统计 gps_stamp_fallback 增长率
```

**返回后**
```bash
# 停止采集, 保留 sensor_logs/ 全部文件供回收分析
```

**回滚预案（DDS 变体若引发异常）**
```bash
cp /home/nvidia/autoware/cyclonedds.xml.bak-20261106 /home/nvidia/autoware/cyclonedds.xml
# 重启栈即回默认 DDS 行为
```

**回机房分析入口**：真车 tegrastats vs 回放态 L1 对照 → 定版优化路线
（闭合票 10/02；INS 复测入票 06）

## 出车门禁（2026-11-06 07:15 通过）

生产合并后 cyclonedds.xml 本尊端到端验证：13 传感节点全载、0 错误行、
concatenated 7.45Hz 流动（与台架基线/变体范围一致）、容器 ~0.97 核处理中。
**出车放行**。产物 l1_produri_20261106_070259/。

---

# 出车执行卡 v2（2026-11-08，0.53 全 GPU 生产态首次实车）

## 与上次的差异（本次验证点）

1. **0.53.2 全 GPU 栈**（CUDA 传感 5 节点+感知 CUDA+TRT）首次实车
2. **四雷达真实贡献**（票 19 ring 修复后，concat ~36 万点/帧 vs 修复前 ~6.4 万）——
   实测真实路况负载/温度下的 concat 波动带（台架 6.7~8.3Hz）
3. **TLR 首次随整机启动**（票 20 接线补全）——确认实车内存预算
4. concat 匹配宽松参数（window 0.15/timeout 0.45）保持不动——四源健康时
   不损失速率，回场按实测源间差收紧（yaml 注释已标）
5. 融合链（roi_cluster_fusion）**保持 false**——一次出车只验一个变更，
   融合翻转留下个窗口
6. 空云预期基本消失（归因=录包丢帧，实车源 10Hz 健康）

## 出发前（办公室，10 分钟门禁）

```bash
# ① 磁盘与内存门禁
df -h /home/nvidia | tail -1          # NVMe 需 >200GB 空闲(录包 0.5TB/h)
free -g                               # available >30GB
docker start autoware-eqm5            # 容器若未起

# ② 栈冒烟(容器内, 无 rviz, 不动传感器——用最近 bag 快速自检)
docker exec autoware-eqm5 bash /tmp/bench_fullstack_053.sh
#   门禁: 装载异常=0, concat ≥7Hz, 死因仅 vanjee×4

# ③ 回滚预案确认
#    栈异常 → 重启时加 use_cuda_pipeline:=false (CPU 链, 今日已验四雷达)
#    DDS 异常 → cyclonedds.xml 有 .bak-20261106 (勿用, 调优版才是生产;
#    真回退 = 移除 CYCLONEDDS_URI 引用, 但会塌到 2.6Hz, 仅保命用)
```

## 现场启动顺序（安全员在位）

```bash
sudo -v                                    # 缓存凭据(相机脚本用)
bash start_all_sensors.sh                  # ① 传感器: INS 先起, 授时门控放行其余
ls -la sensor_logs/tegra_*.log | tail -1   # tegrastats 自动采集在增长

# ② 全栈(容器内, 无 rviz, 真实传感器替代 bag):
docker exec autoware-eqm5 bash -c 'setsid bash -c "
set +u; source /opt/ros/humble/setup.bash
source /home/autoware/install/setup.bash
source /home/eqm5/description/install/setup.bash
source /home/eqm5/driver/install/setup.bash; set -u
export CYCLONEDDS_URI=file:///home/autoware/cyclonedds.xml
ros2 launch eqm5_vehicle_launch autoware_eqm5.launch.xml \
  launch_localization:=false rviz:=false \
  map_path:=/home/eqm5/map/nav_map_v1 data_path:=/home/aw/autoware_data/ml_models" \
  > /tmp/vehicle_stack.log 2>&1 & disown'

# ③ 启动门禁(30s 后):
grep -c "Loaded node" /tmp/vehicle_stack.log   # 预期 ~24
grep -c "constructor threw" /tmp/vehicle_stack.log  # 必须 0(全开形态内存看票20)
free -g                                        # available >20GB
# 远端笔记本: Foxglove → ws://192.168.31.202:8765 看实时
```

## 行驶中（20-30 分钟正常道路，安全员全程在位）

- tegrastats 全程自动（sensor_logs/）
- 远端 Foxglove 盯: concat/地面分割/rois0 hz、/perception/.../traffic_signals
- ⚠️ AGENTS.md 安全红线: 节点启动即"愿意自动"(看门狗 500ms 把关);
  进出自动模式=瞬时按钮; 接管=踩刹车/CDS1 通道/Cancel
- 遇栈异常: 先 `docker exec autoware-eqm5 pkill -f "[r]os2 "` 停栈,
  不影响传感器; 需要时 use_cuda_pipeline:=false 重启

## 停车顺带项（同上次的 10Hz/授时复测）

```bash
sudo tztek_camera.sh init                # 10Hz 触发
sudo tztek-jetson-tool-camera-no-show 0 1920 1080   # 应 10.00 fps
grep -c "constructor threw" /tmp/vehicle_stack.log  # 行驶后复检=0
free -g && docker stats autoware-eqm5 --no-stream   # 内存峰值记录
```

## 回场后

```bash
# 录包已由 start_all_sensors 流程覆盖; 回收:
python3 src/eqm5_ins570d/tools/timesync_report.py <最新bag目录>   # 源间戳差
# → 若 <30ms: 收紧 concat 参数(yaml 两处 0.15/0.45→0.05/0.2)
# analyze_trip.py 流程分析 tegrastats → concat 波动带定版(票17)
# TLR 内存结论回填票 20
```

## 2026-11-10 增补（票 22/23/24 计量与治理结论, 出车前必读）

**本轮上车变更清单（相对上次）**:
- 地分 CUDA 池 256→192MB（票 20 候选提前落地, 台架 0 异常通过）
- **TLR 整链暂关**（入口 use_traffic_light_recognition 默认 false, 2026-11-10
  四项排查实证其命名空间解析到 camera6/7 = 无数据死重 8 节点+TRT 引擎;
  装载验证 25→15 节点 0 异常; 票25② 修复+台架验证后翻回 true）
- 其余不变: 融合链默认 false

**形态纪律（票 08/02 实证, 直接决定 GR3D 曲线形态）**:
- 观测端至多一个: 远端 Foxglove **或** 车 rviz, 二选一
- 行驶态不开 rviz; 观测不需要定位/规划时关（裁剪形态 GR3D 0-29% 实证）

**计量挂载（出车数据一次拿全, 补预算表 v2 缺的三块）**:
```bash
# 起栈后、起步前挂 240s, 行驶中再挂一段（容器内）:
docker exec autoware-eqm5 bash -c 'source /opt/ros/humble/setup.bash; \
  source /home/autoware/install/setup.bash; source /home/eqm5/description/install/setup.bash; \
  python3 /home/eqm5/description/tools/eqm5_meter_probe.py 240' | tee /tmp/meter_live.log
# 目标真值: CenterPoint@10Hz 输入的 p50/p95、TLR 三模型时延、定位链时延
```
- tegrastats 采集已修（l1_live_ab.sh 宿主直跑）, 全程自动, 回场分析对照
  budget-baseline-20261110.md 三形态表

**检测链活性前提（票 23 台架实证, 易踩）**:
- `launch_localization:=false` 形态下 map→base_link TF 断, CenterPoint
  逐帧静默 skip（TRT 不推理）、compare_map_filter 全丢、TLR map_based 退化
  ——要检测数据必须 `launch_localization:=true` + 给初始位姿（GNSS 或
  RViz 2D Pose Estimate）
- 门禁增查: `grep -c "Fail to preprocess" /tmp/vehicle_stack.log` 必须 0

**决策预告（回场后定, 不在车上做）**: 若实车 10Hz 输入下 CenterPoint 脉冲
挤占链路（对照预算表判据）→ 优化批开: TLR 按需(票07) + yolox INT8(票22
快照 -29%) + [需拍板] 检测降频。若各链 hz 达标 → 脉冲问题闭环不再治理。

## 2026-11-11 出车对照(必读配套)

预期性能/验证点/悬案裁决/回场一键分析, 全部在:
`.scratch/perf-headroom/vehicle-trip-20261111-expectations.md`
出车前过一遍 §3 形态纪律, 回场按 §4 对账表逐项填。
