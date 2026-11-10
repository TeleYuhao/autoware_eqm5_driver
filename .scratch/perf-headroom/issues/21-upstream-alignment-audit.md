# 票 21: 上游版本对齐审计——我们已经是 autoware 2.1.0 对齐状态

- created: 2026-11-10
- status: 审计完成, 无需升级动作
- labels: wontfix

## 背景

用户问: "autoware 整体已更新到 2.1.0, universe 已 0.53.2, 是否整体升级对齐?"

## 事实核对(2026-11-10, 经 gh-proxy 实测上游)

**2.1.0 是 autoware 主仓(元仓库)的发布号**, 其 `repositories/autoware.repos`
pin 的组件组合:

| 组件 | 2.1.0 pin | 本地现状 | 判定 |
|---|---|---|---|
| autoware_core | 1.10.0 | 1.10.0 @384bcd47 | ✅ 一致 |
| autoware_universe | 0.53.2 | 0.53.2 @62a5739d4d | ✅ 一致(+6 本地补丁) |
| agnocast | 2.4.1 | 2.4.1 @a6034b5 | ✅ 一致 |
| autoware_launch | 0.53.0 | 0.53.0-2-g71abe2dd | ✅ 一致 |
| autoware_utils | 1.11.0(拆分包) | 拆分包已装(utils_debug/geometry/…) | ✅ 一致 |
| autoware_msgs | 1.13.0 | 票 16 迁移已按 1.13 适配 | ✅ 一致 |

上游三仓最新 tag: autoware=2.1.0, core=1.10.0, universe=0.53.2
—— **没有任何组件比我们更新**。

## 结论

- "升级到 2.1.0"是版本号误读: 2.1.0 不是更新的组件, 而是元仓库对我们
  现有组合(core 1.10.0 + universe 0.53.2 + agnocast 2.4.1)的发布认证。
- 本地 6 个补丁(空云守卫/row_step/ring 序向×2/CUDA12.6 blackboard/
  ML manifest v4.1)是 upstream 缺失的修复, 属"领先"而非"落后",
  走 upstream-0001~0003 PR 路线上游。
- 部署形态差异(TZTEK 容器三树 vs meta 仓库 setup/ansible)为设计选择。

## 后续机制

- 上游跟踪: 每月一次三仓 `git ls-remote --tags` diff(1 分钟),
  universe 0.54 / core 1.11 发布时再评估升级(独立窗口,
  参照票 16 迁移流程: 备份 install → 全量编 6-10h → 补丁移植 → 回归)
- 本次审计的 autoware.repos 可作为长期 pin 对照清单
