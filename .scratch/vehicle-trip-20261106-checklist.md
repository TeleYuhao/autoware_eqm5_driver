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
