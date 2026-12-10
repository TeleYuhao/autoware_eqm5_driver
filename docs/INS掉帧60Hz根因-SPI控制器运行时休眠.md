# INS/组合导航掉到 60Hz 的根因与修复：SPI 控制器运行时休眠

- 日期：2026-12-07 定因并修复，2026-12-08 冷开机复验
- 现象：相机起来后 2.5~5 分钟，INS570D 的 `link` 从 100 fps 掉到约 60 fps，IMU/组合导航话题同步变 60Hz；停掉相机后恢复。
- 结论：已修复。修复后相机 30fps 满载下 INS 保持 100 fps。

## 1. 现象与复现

1. 重启，只起 INS：`link: 100.0 fps (63B=0)`。
2. 起相机（`ros2 launch eqm5_camera camera.launch.py`，硬件触发 7 路）。
3. 等 2.5~5 分钟，INS 日志出现 `link: 60.x fps (63B=递增) xor_fail=递增`。发布 30fps 时约 2.5 分钟塌，10fps 时约 5 分钟。

只跑 CPU 压力不起相机不会复现；固定 CPU/GPU 主频（`jetson_clocks`）无效；先起相机还是先起 INS 无关。

## 2. 数据通路

```
INS570D → RS422 → 422转232 → 域控 32PIN → WK2124(SPI 扩展串口, 256B FIFO)
        → SPI(c260000.spi) → 内核驱动 wk2xxx_spi.ko → /dev/ttysWK1 → ins570d_node
```

WK2124 在 115200 波特下每毫秒进 11.5 字节，FIFO 的余量只有约 22ms。超时没人取，字节就在芯片里丢掉。

## 3. 根因

用内核探针（ftrace/kprobe）在掉帧状态下逐层测得：

| 层 | 实测 | 说明 |
|---|---|---|
| 送往上层的数据 | 溢出字节带 `TTY_OVERRUN` 标志 | 每次 FIFO 溢出前有 32~46ms 没有取数 |
| 一次取数 | 约 11 笔 `spi_sync` 串行 | `wk2xxx` 内核线程（SCHED_FIFO 50）执行 |
| 单笔 `spi_sync` | 中位 266µs，p99 3.5ms，最大 71ms | 正常应为几十微秒 |
| 其中真正的传输 | `tegra_spi_transfer_one_message` 中位 43µs | 不是瓶颈 |
| 其中 SPI 控制器中断 | 硬中断处理 2µs，所在核中断及时 | 与 CPU 被占、中断延迟无关 |
| **其中电源唤醒** | **`__pm_runtime_resume` 最大 71ms** | **5 秒内 50 笔超过 10ms 的事务全部卡在这里** |

成因：SPI 控制器 `c260000.spi` 默认 `power/control=auto`，两笔传输之间会自动进入运行时休眠。`wk2xxx` 驱动每笔事务都调用一次 `spi_sync`，其中约 67% 要先把控制器唤醒，唤醒过程经 `tegra_bpmp_transfer` 向 BPMP 固件请求时钟（每秒约 550 次）。

相机运行时，这个唤醒会成簇地卡住：每秒一簇，一簇 8~9 笔，每笔 30~33ms 或 61~63ms。一簇合计约 300ms，远超 FIFO 的 22ms 余量，于是溢出、丢帧。

INS 设备本身始终在正常发 100Hz，线路和 WK2124 芯片没有问题。

## 4. 修复

禁止该控制器运行时休眠：

```bash
echo on > /sys/devices/platform/bus@0/c260000.spi/power/control
```

已固化为系统服务 `/etc/systemd/system/eqm5-spi-awake.service`（开机自启）。

回滚：

```bash
systemctl disable --now eqm5-spi-awake.service   # ExecStop 会写回 auto
rm /etc/systemd/system/eqm5-spi-awake.service && systemctl daemon-reload
```

## 5. 验证

### 2026-12-07 修复当场（相机 30fps 运行中，不重启、不停相机）

| 指标 | 写入前 | 写入后 |
|---|---|---|
| INS `link` | 59.0 fps | 20 秒内 91.9，之后 99.6~100.2 fps，持续约 5 分钟 |
| 坏帧计数 `63B` | 持续递增（156→179） | 停在 179 |
| `spi_sync` | 中位 266µs，p99 3.5ms，最大 71ms | 中位 42µs，p99 209µs，最大 0.83ms |
| `tegra_bpmp_transfer` | 约 550 次/秒 | 0 次 |
| IMU 话题 | — | 98.9Hz |

### 2026-12-08 冷开机复验

- 服务 10:12:06 开机时启动成功（`Result=success`），`control=on`、`runtime_status=active`。
- 控制器累计休眠时间仅 3.5 秒（服务启动之前），累计活动 189 秒。
- INS 起来后 45 秒内 `link: 100.0 fps (63B=0 xor_fail=0)`，相机同时在跑。

## 6. 复查方法

日常只看 INS 日志：`link: 100.x fps (63B=0 ...)`。若要重测 SPI 事务耗时，用 `/home/nvidia/bench/insdiag/trace10.sh 5 <前缀>` 录 5 秒，再 `python3 ana12.py <前缀>.trace`，看 `spi_sync` 的 p99 是否在几百微秒以内。

## 7. 未闭环

- 相机运行时电源唤醒为什么成簇卡 30/62ms（每秒周期），上游来源未追。本修复是让控制器不休眠从而绕开卡点，不是消除它。
- 修复后的连续观察只有 5 分钟量级，没有做 30 分钟以上的长时验证。
- 同期发现的两个独立问题不在本文范围：相机 05/06/07 白屏未定位；相机硬件触发初始化会盖掉 CPLD 时间寄存器使 GPRMC/PPS 死锁（`cpld_filter` 垫片方案已于 12-07 按用户指令还原，问题仍在）。

## 8. 作废的早期结论

以下说法在定因过程中被提出过，均无实测支持，不要再引用：

- “相机 DMA/中断拖坏 WK2124 的 SPI 读取、字节间插 0x00、SPI 事务级读错”
- “闭源 `wk2xxx_spi.ko` 无法修，只能把 INS 迁到原生 UART 或 USB 转串口”（票 02 基于这个结论，已不必要）

探针脚本与原始数据在 `/home/nvidia/bench/insdiag/`，过程记录见 `.scratch/ins-link-degradation/issues/01-binary-link-degradation-mode.md`。
