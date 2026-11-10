# 2026-11-11 出车对照文档——今日改动·预期收益·验证点(2026-11-10 定版)

> 用途: 明天上车测试的预期对照基线。所有"预期值"均有实测依据(标注来源);
> 回场后按 §4 验证点逐项对账, 悬案按判读规则裁决。
> 配套: 出车执行卡 `.scratch/vehicle-trip-20261106-checklist.md`(操作流程)。

## 1. 今日(2026-11-10)改动清单与预期收益

### 1a. 上车生效的软件/配置改动

| # | 改动 | 提交 | 预期收益 / 解决的问题 |
|---|---|---|---|
| 1 | **centerpoint 订阅器传消费流**(getStream()+第4参, Release 重编) | universe `a67440f315` | user_stream 告警 1→0(台架已证); 进程级 CUDA 同步消除 + use-after-free 风险封堵; **实车 cyclic 真值是本补丁的最终检验** |
| 2 | **TLR 整链暂关**(入口 use_traffic_light_recognition=false) | desc `9f48abae` | 死重摘除: 25→15 节点, 省 8 节点+4 个 TRT 引擎显存; TLR 命名空间/模式已修好待两道闸(图话题 remap+地图红绿灯元素), 本趟不随车 |
| 3 | **地分 CUDA 池 256→192MB** | param(yaml) | 加载期 OOM 消除(台架实证: 256MB 与 TRT 引擎构建峰值撞车崩节点); 票20 候选提前落地 |
| 4 | **tegrastats 采集修复**(l1_live_ab.sh 容器内→宿主直跑) | 脚本 | 11-09/11-10 两批实车 GPU 数据全空的根因; **明天 GPU 曲线第一次全程在线** |
| 5 | lo 多播开启 + systemd 持久化(multicast-lo.service) | 宿主机 | DDS 告警噪音归零 + 单核 2-4 点微收益(A/B 矩阵) |
| 6 | ring 序向 CPU+CUDA / OpenCV 治理 / concat 窗口 0.45/0.15(回放值) | 此前会话已在 | 四雷达 36 万点恢复等(既有状态, 非今日新变) |

### 1b. 不随车生效(留档备用)

- TLR launcher camera_01 定制 + whole_image 模式(launcher `e33e0fbb`)——等地图红绿灯元素(制图侧)+解压器 remap(1 行)后翻 true
- yolox INT8 快照(FP16 5.20ms→INT8 3.69ms, -29%)——优化批弹药
- nsys 入容器 + 三粒度计量台架(meter_budget/meter_resources)——回场分析工具

### 1c. 文档/票据(全部已提交)

票21(上游对齐,无需升级)/ 票22(INT8-DLA 决策+快照)/ 票23(算力治理三层)/
票24(并行会话: concat 回放饥饿)/ **票25(检测链缺口修复终账)** /
budget-baseline v1-v3(三粒度资源账本)/ research/int8-dla-orin.md /
上游 issue 包 v4(ring 序向主案, 待用户提交)/ AGENTS.md 复盘批(`e76590f`)

## 2. 明天预期性能(上车形态 = 15 节点 + 融合 off + TLR off)

| 指标 | 预期 | 依据 | 置信度 |
|---|---|---|---|
| concat 输出 | **~10Hz(10.0±0.2)**, 授时收敛后 | 11-10 实车 10.16Hz | 实测 |
| CenterPoint | p50 38-47ms, ~10Hz, 15-25 obj/帧(视场景) | 台架 38.2ms 不随输入率变 | 高 |
| 聚类/地分/OGM | p50 <30ms 全预算内 | 预算表 v3 六轮复证 | 实测 |
| tracking 输出 | ~10Hz, 20-28 obj/帧 | 台架 9.8Hz@25.8obj | 高 |
| **cyclic p95** | **150-250ms**(台架 445ms 伪影消失) | 445=concat 0.45s 超时伪影; 实车对齐源无此效应 | 中高(**验证点①**) |
| GR3D avg | **28-35%**(台架 18.4%@5.8Hz 输入翻倍) | 38.8ms×10Hz≈39% busy | 中 |
| GR3D p95 | 脉冲仍打 90%+, 0-99-0 更频但均值更低 | 同上 | 中(**验证点②**) |
| CPU | 容器 ~150-180% + 驱动全套, 12 核可容 | 台架 117%@5.8Hz + 票08 | 中 |
| 内存 | 起点 19-21GB → 30min 后 25-28GB | 票08 爬升曲线 | 中(**验证点③**) |
| 温度 | gpu <50°C 不降频(MAXN) | 台架满载 37.6°C | 高 |
| TLR / detection/objects | 0(设计如此: TLR 已关 / 上游默认) | 票25 | 确定 |

## 3. 出车形态纪律(违反则数据作废)

1. **观测端至多一个**(rviz 或 Studio 二选一); 行驶态不开 rviz
2. **授时收敛(±10ms)后再起栈**(sync_steps 进行期 concat 恶化 + EKF 发散风险, 票02)
3. 起栈后门禁: `grep -c "Fail to preprocess" /tmp/vehicle_stack.log` = 0
   (≠0 = CenterPoint 在静默跳过, map TF 断)
4. meter_probe 起步前 + 行驶中各挂 240s(命令在执行卡增补节)

## 4. 验证点对账表(回场后逐项填)

### 悬案裁决(三个)

| # | 悬案 | 预期 | 若符合 | 若不符 |
|---|---|---|---|---|
| ① | cyclic p95 445ms = 回放伪影? | 实车降到 150-250ms | 归因闭合, 台架 cyclic 治理永久关闭; user_stream 补丁结案 | 仍 ~450ms → 另有真因, 优化批重开调查(候选: DDS/调度) |
| ② | 10Hz 下 GPU 脉冲取舍 | avg 28-35%, 脉冲不挤压链路(各 hz 达标, 无后段恶化) | **检测降频不启动**, 脉冲问题闭环 | 脉冲挤压链路 → 降频决策提上日程(拍板: 10→5Hz 检测) |
| ③ | +7GB 内存泄漏归属 | 30min 爬 5-7GB 且斜率稳定 | 泄漏候选成立, 优化批定位(候选: 长跑栈/驱动) | 不爬或饱和 → 票08 泄漏候选关闭 |

### 常规指标(预期 vs 实测)

| 指标 | 预期 | 实测(回场填) |
|---|---|---|
| concat hz | 10.0±0.2 | |
| centerpoint hz / p50 | ~10 / 38-47ms | |
| tracking hz / obj | ~10 / 20-28 | |
| GR3D avg / p95 / max | 28-35 / >90 / 99 | |
| RAM 峰值 / SWAP | 25-28GB / <1GB | |
| gpu 温度峰值 | <50°C | |
| 构造异常 / 进程死亡 | 0 / 0 | |
| UDP 丢包(netstat -su) | 0 增长 | |

## 5. 回场后一键分析

```bash
# tegrastats 汇总(sensor_logs/ 最新 l1_live_*/tegrastats.log)
python3 - "$OUT/tegrastats.log" <<'EOF'
import sys, re
gr, ram = [], []
for line in open(sys.argv[1], errors="replace"):
    if m := re.search(r"GR3D_FREQ (\d+)%", line): gr.append(int(m.group(1)))
    if m := re.search(r"RAM (\d+)/(\d+)MB", line): ram.append(int(m.group(1)))
n=len(gr); sv=sorted(gr)
print(f"GR3D n={n} avg={sum(gr)/n:.1f}% p95={sv[int(n*.95)]}% max={max(gr)}% RAMmax={max(ram)}")
EOF
# meter_probe 表: 直接读 meter_live.log(p50/p95/预算判定列)
# 授时对齐: python3 src/eqm5_ins570d/tools/timesync_report.py <最新bag>
# 授时 <30ms → concat 窗口收紧 0.45/0.15→0.2/0.05(两个 param.yaml)
```

## 6. 明确不做/不预期的事

- TLR 输出 = 0(已关, 需地图红绿灯元素才能开, 不算故障)
- detection/objects = 0(上游默认, 消费 tracking/objects)
- INT8/DLA/降频——全部等本趟数据裁决后再动
- 台架侧 cyclic 治理——等验证点①裁决
