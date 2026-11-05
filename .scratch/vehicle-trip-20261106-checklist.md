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
