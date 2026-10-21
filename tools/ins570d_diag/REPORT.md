# INS570D 频率实测与稳定化报告（模板）

> 用法：车上 Jetson 执行 `bash tools/ins570d_diag/run_diag.sh`（默认每档 300s），
> 完成后 `python3 tools/ins570d_diag/summarize.py tools/ins570d_diag/results/<时间戳>`，
> 把输出粘到本文对应小节。**斜体占位为待填项。**

## 1. 测试条件

- 日期 / 车辆：*待填*
- 串口：`/dev/ttysWK1`（默认；若已换 ttyTHS 请写实际口）
- 每档抓包时长：300s（设备上电 ≥5 分钟稳定期后开始）
- 环境：车上静止，IGN ON

## 2. 两档原始统计（粘 summarize.py 输出）

*待填（markdown 表）*

## 3. link: 日志样本（驱动节点 5s 一行，各粘 3~5 行）

```text
115200 档：
*待填：link: ... fps ... (63B=.. 88B=..) xor_fail=.. buffered=..*

230400 档：
*待填*
```

## 4. 根因结论（5 类之一）

| 类别 | 判定特征 | 本次命中 |
|---|---|---|
| ① 设备输出频率=100Hz | 正确波特率下 fps 95~105、XOR≈100% | |
| ② 88B@115200 线路饱和 | 115200 fps 110~132 且 88B 主导；230400 达 ~150 | |
| ③ 波特率两端不匹配 | 一档/两档零帧 | |
|④ ttysWK1 桥接丢字节 | XOR<98%/双失败多（dmesg overrun 佐证） | |
| ⑤ 设备混发 NMEA | raw 流大量 `$G` | |

**结论：***待填（粘 summarize.py 的"根因结论"行）*

## 5. 最终配置（三选一，不允许"再观察"）

- **改启动参数**：`ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=*值*`
- **改设备配置**：*如需 150Hz → 导远上位机改输出频率；混发 NMEA → 关闭 NMEA*
- **换串口**：*换 ttyTHS 硬串口*

**本次最终动作：***待填*

> 若确认为 ①（设备 100Hz 出厂配置）：**功能可用、文档需改**——
> README/AGENTS.md 中 "~150Hz" 改为实测值，不强追 150Hz。

## 6. 复测记录（最终配置下）

```bash
ros2 launch eqm5_ins570d ins570d.launch.py baudrate:=*值*
ros2 topic hz /sensing/imu/imu_data        # 观察 >=60s
```

- 均值：*待填 Hz*；抖动范围：*min~max Hz*；节点 link 行 fps：*待填*

## 7. 遗留待确认项

- [ ] *如结论为 ④：dmesg overrun 是否持续；换口后是否消失*
- [ ] *如结论为 ⑤：关闭 NMEA 后帧率/XOR 复测*
- [ ] 文档同步：README「波特率矛盾」小节按结论收口
