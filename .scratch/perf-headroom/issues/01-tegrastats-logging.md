# 01: tegrastats 常驻留档——运行期资源占用的可回溯测量

**Status:** ready-for-agent

**问题（2026-11-05 教训）：** 11-04 全栈运行日志只能给出告警签名
（丢云/CUDA 票据未消费/掉率），无法事后回答"当时 CPU/GPU 各占多少、
哪个进程吃满"——机器重启后 dmesg 也丢了。后续所有算力决策
（voxel、帧率、agnocast）都缺量化依据。

**Scope：**
- [ ] `start_all_sensors.sh` 启动时后台起 `tegrastats --interval 1000`
      写 `sensor_logs/tegra_<YYYYmmdd_HHMM>.log`，退出时清理
- [ ] 日志文件纳入现有轮转/清理逻辑（sensor_logs 已 gitignore）
- [ ] 上车跑一次全栈，回收 CPU/GPU/EMC 占用与进程分布，回填
      02（voxel）与 05（motion comp）的决策依据

**Blocked by:** 无

## Comments

**2026-11-05 创建：** 本票是 perf-headroom 全组的测量前置。
