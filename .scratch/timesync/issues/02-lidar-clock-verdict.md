# 02: 雷达设备时间判定与切换（D1 落地）

**What to build:** 雷达时钟源判定工具：对实车抓包或在线数据流，输出每台雷达（4×Vanjee）包内 clock_source 字节值与"设备时间戳 − 主机收包时间"的 δ 曲线——缓慢斜线=自由钟（未同步，不可用设备时间）；贴合=已被同步（可切换）。按结论执行配置切换（use_sensor_time）；结论为"未同步"则切换为 no-op，仅在诊断报告中留档。D1 的结论记录在票内 Comments，供 05 汇总。

**Blocked by:** 01（测量须在主机钟已授时步进后的系统上做，δ 才相对 GPS 有意义）

**Status:** done（工具就绪；D1 实测与切换待上车）

- [ ] 对一次实车数据（抓包或录包）输出每台雷达的判定报告（clock_source 值 + δ 曲线 + 可否切换结论）——**待上车**（本机无雷达抓包）
- [ ] 结论=已同步的雷达切换 use_sensor_time，录包复测点云戳与 IMU 的 δ 收敛——**待上车**
- [ ] 结论=未同步的雷达保持主机时间，报告入档——**待上车**
- [ ] D1 结论（每台雷达时钟源状态）写入本票 Comments——**待上车**（下方留模板）

## Comments

**2026-10-28 实现（timesync 集成分支，开发侧完成）：**

- 判定工具 `src/nebula_vanjee/nebula_vanjee/tools/lidar_clock_verdict.py`
  （纯 python3 无 ROS 依赖）：
  - **离线 pcap 模式（车机主流程）**：`sudo tcpdump -i eno1 -w /tmp/lidar.pcap
    'udp and dst portrange 2001-5001'` 采 3~10 分钟 → `python3
    lidar_clock_verdict.py /tmp/lidar.pcap`；支持 EN10MB/raw/SLL 链路层与 VLAN，
    pcapng 提示先 `editcap -F pcap` 转换；
  - **在线模式**：`--udp 2001,3001,4001,5001`（需先停雷达驱动释放端口）；
  - 每台输出：clock_source 字节分布（偏移 39，语义厂商未在代码中标注，仅如实
    记录）+ δ（设备戳−主机收包时刻）起点/中点/终点 + 最小二乘斜率(ppm)；
  - 判定门限：|斜率|≤10ppm 且 ≥200 包/≥60s → 已同步（自由晶振 20~50ppm 被稳稳
    排除）；不足样本明确报"样本不足"不硬判；
  - 端口映射：2001=front(.20) 3001=rear(.30) 4001=left(.40) 5001=right(.50)。
- 合成 pcap 测试 `test_lidar_clock_verdict.py`：同步（δ=0）与自由钟（+50ppm、
  偏 −2.5s）两台 120s@100Hz → 判定/斜率/分布断言全过。
- 与既有 `vanjee_packet_inspector.cpp`（逐包调试）互补：本工具做统计判定。

**上车流程（D1 执行，主机钟须已授时——先跑 01 的编排）**：

1. 抓包 5 分钟 → 跑工具 → 把 4 台的 JSON 结果贴到本 Comments；
2. 判"已同步"的：对应 `src/nebula_vanjee/nebula_vanjee/config/*.param.yaml`
   `use_sensor_time: false → true`，重编/重启后录包，用 `timesync_report.py`
   （票 04）复测该雷达 lidar−IMU δ 是否收敛；
3. 判"未同步"的：不改配置（no-op），报告入档；
4. 结论表（模板）：
   | 雷达 | clock_source | 斜率(ppm) | 结论 | 动作 |
   |---|---|---|---|---|
   | front | 待测 | 待测 | | |
   | rear | 待测 | 待测 | | |
   | left | 待测 | 待测 | | |
   | right | 待测 | 待测 | | |

**2026-11-06 判定方法升级（WLR-760A V3.1 / 750E V0.0.3 官方手册 + 驱动核对）：**
1. 驱动已解析包内**时钟源字段**（`vanjee_packet.hpp:223` `clock_source = packet[39]`，
   760/750 布局一致：u8 clock_source + u32 秒 + u32 纳秒 @off 39）——D1 首要判据
   从"时间戳连续性斜率"升级为**直接读 clock_source 字段**：760A 锁定后应读 3(PTP)/4(gPTP)，
   750E 出厂默认即 3(PTP)。字段直读 + 斜率复核双保险；
2. 包内时间戳语义（手册实锤）= **周期内第一个点的测距数据产生时刻**（Unix epoch
   秒+纳秒），非整帧中心——切 use_sensor_time 后点云戳的含义以此为准；
3. 前置依赖更新：D1 之前雷达须先 PTP 从时钟锁定（票 11 台架：linuxptp + ptp4l@eno1），
   否则时钟源字段恒为 1（内部自由钟），抓包判"未同步"没有意义；
4. 750E 状态包（每秒自发）另有时间同步状态字段（字节 72），可与 clock_source 交叉验证。
