# 10: INS 软件步进退为 fallback

**What to build:** v1 软件步进（`sync_host_clock`）从默认路径退为 fallback：① 两个一键启动脚本不再默认下发 `INS_SYNC_HOST_CLOCK=1`（改为 0 或删除下发逻辑），`TIMESYNC_GATE` 判据已换 chrony（票 08）后此改动才生效；② `ins570d_node` 的步进代码**保留不删**（`sync_host_clock` 参数、L3 守卫、δ 测量全部保留，作为 chrony 失效时的手动回退路径）；③ 文档同步：§3 参数表默认值更新（`INS_SYNC_HOST_CLOCK` 默认 0）、§7.3 反转表落地确认；④ selftest 回归（T9 GPS 换算等 136 项）确认代码保留无破坏。

**Blocked by:** 08

**Status:** ready-for-agent

- [ ] 启动脚本默认不下发 sync_host_clock=true
- [ ] 步进代码路径保留，`INS_SYNC_HOST_CLOCK=1` 手动开启仍可用（回归验证）
- [ ] selftest 136 项全过
- [ ] D3 setcap 降级说明写入文档（仅 fallback 需要）
- [ ] §3 参数表与 §7.3 同步

## Comments

**2026-11-05 grilling 定案：** 步进与 chrony 不能同时管钟（拉锯见手册 §4 :140-144 与票 06 讨论）；v2 下 chrony 主、步进退 fallback。推导结论：L3 守卫保留（转为护 fallback 路径），毒帧对主机钟的威胁消失；票 06（INS GPS 打戳回退）影响在票 09 落地后自动降级（主机钟已锁，回退戳亦准）。
