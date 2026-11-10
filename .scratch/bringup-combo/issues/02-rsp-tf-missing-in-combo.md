# 02: eqm5_all 与栈组合场景 robot_state_publisher（TF）缺口——concat 丢帧主因

**Status:** done（2026-11-10 实车定位并恢复，归档根因）
**Priority:** high（concat 掉帧直接推手）

## 现象与定位

实车 concat 输出 1.3~5.5Hz（目标 10Hz）。逐层排查（授时/UDP 丢包/GPU 争抢/
窗口参数）后定位：**crop_box 报 "base_link does not exist"**——组合场景中
robot_state_publisher 无归属：eqm5_all 不起它、栈 launch_vehicle:=false 不含
vehicle.launch.xml（TF 提供方）、l1 台架残留的 rsp 被全停清掉 → TF 树缺失 →
crop 无坐标变换 → 传感链输出空/失败 → concat 四源凑不齐掉帧。

**补起 rsp（vehicle.launch.xml launch_vehicle_interface:=false 台架同款）后
concat 立即恢复 10.16Hz，三段采样 10.10/10.02/9.99 稳定。**

## 处置

- 临时（已做）：显式补起 rsp
- 正解：组合场景挂载清单固化（eqm5_all + rsp(vehicle.launch.xml) + 栈 + 至多
  一个观测端）；或 eqm5_all/栈任一侧增加 rsp:=auto 逻辑（检测 map→base_link
  TF 是否存在）。与票 01（底盘双开）同为组合编排缺口。

## 附带结论（同日排查）

- GPU 20-99 震荡 = 感知推理脉冲 + localization/planning 链持续重载叠加；
  裁剪（关 localization/planning/api/system）后 GR3D 0-29%（均值~7%）平稳
- 授时排查：sync_steps=16→20（步进进行中）期间 concat 恶化为叠加因素；
  offset 收敛（-2.9ms，步进停）+ TF 修复后 10Hz 稳定——授时非主因，
  但组合场景应等授时收敛（±10ms）再起栈（EKF 曾因步进+漂移发散至 1e14m，
  见同日记录）
