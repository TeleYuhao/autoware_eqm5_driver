# 14: CUDA 链 TF-miss 正确性缺陷——静默单位阵/部分源丢弃（实测复现）

**Status:** ready-for-agent（深层 cherry-pick #13134-36 类或等 0.53；修复前 GPU 迁移维持 P1 长期档）

**实证（2026-11-06 凌晨双链对照，dual_compare_20261106_051743）：**
- 干净机双链并行（CPU 13 节点 + CUDA 5 节点，同 bag 同 TF 源 robot_state_publisher 16 segments）
- CPU 链输出正常（四路 status=0、点数 17-35 万、x max 201m 远场完整）
- **CUDA 链输出残缺**：`transformed_raw_points[...] is nullptr` 持续刷屏
  （四路逐源变换间歇失败）；输出点数恒 22.6k→45.8k（部分源被跳过的残缺批）
- **空间签名坐实静默单位阵**：CUDA 输出 x max 5.9m / y min -26.9m /
  z max 8.8m = 左雷达本地系坐标（未变换到 base_link）——正是
  upstream-agnocast-solution-research.md 预判的 0.51 "TF 查不到时静默
  用单位阵"缺陷的实测复现
- 三 patch（含 #13157 错误守卫）已在树，**未能覆盖此 TF 路径**

**对照数据：** 见 e1-v8-lidar-chain-findings.md 的 L1 定版对照节
（CUDA 链性能维度成立：容器 CPU 0.247 vs 0.945 核 = 3.8× 降耗、
GR3D 17.6%、bag 实时、零节点异常——**性能可行、正确性受阻**）。

**修复路径（二选一）：**
1. 深层 cherry-pick：#13134-36 类 TF 健壮性修复（lookup 失败显式报错/
   重试，替代静默单位阵）——评估与 0.51 树的冲突面
2. 0.53 升级时一并解决（TF 修复已进 0.52+）

**修复前约束：** GPU 迁移维持 P1 长期档，不落生产；语义逐字节对照在
缺陷修复前无意义（输出本身残缺）。

**Blocked by:** 无（bench 可复现：dual_compare 脚本 + 同 bag 即可复验修复效果）

## Comments

**2026-11-06 立票：** 来源——票 12 POC 残留①语义对照执行时发现。
上游客证：#13157 已应用但只加了错误守卫，TF 静默单位阵路径未被覆盖；
#13134-36 为 TF 健壮性专项（调研预判正确）。

## 2026-11-06 05:50 补丁验证反转（重要）

本地安全补丁（两个 TF-miss else 分支）应用后重建 + 双链对照复测：
- **TF-MISS 日志零触发**——transform_opt 全部"成功"返回，我的分支
  根本没走到
- 但错误数据依旧：cuda 输出仍是本地系签名（x max 5.9 / y min -28 /
  count -93%），且 concat 持续刷 `transformed_raw_points[...] is
  nullptr, skipping publish`（四路逐源变换结果为 null）
- 段错误清零（safe_read 生效，61 对照组完整跑通 ✓）

**缺陷定位修正（比"静默单位阵"更深）**：CUDA 变换管线自身产出
null/错误系数据——发生在"prep 输出(GPU) → concat 逐源变换(GPU)"
链路内部，不是可补丁的回退分支。0.51 的该管线缺陷 = 上游 0.52+
系列 TF/变换修复（#13134-36 类，均基于 0.52+ 文件态不可直接
cherry-pick）的修复对象。

## 终局判定（更新）

- 修复路径①（最小本地补丁）：**已验证不可达**——补丁不触达缺陷本体
- 修复路径收敛为：**0.53 升级一并解决**（或投入上游级调试 0.51
  CUDA 变换管线，成本≈升级本身）
- GPU 迁移维持 **P1 长期档**：性能证据链完整（3.8×/GR3D 17.6%），
  正确性修复与 0.53 升级绑定
- 语义逐字节对照：在正确性修复前**无意义**（输出残缺），撤销

## 2026-11-06 05:55 根因精确化（终局）

TF-MISS else 分支零触发 + 错误数据依旧 → 缺陷不在 lookup 失败路径。
**第一因定位**：0.51 cuda_pointcloud_preprocessor 在
use_3d_distortion_correction=false 配置下**不做 传感器系→base_link
的点变换**（其 TF 仅覆盖 IMU 路径），却将输出 frame_id 改标
base_link → concat 见 frame_id==output_frame → 按同帧跳过自身变换
（我加的 else 永不触发是正确行为）→ base_link 语义的裁剪框
（x∈[-1.05,3.99] 等）切在雷达本地系点上 → 远场全丢、仅存近场
幸存者（22.6k ≈ 四路各自近场幸存者之和，与观测完全吻合）→
残缺点云以 base_link 名义发布。concat 的 "transformed null" 刷屏
= keep_input_frame 输出路径对部分源的次级现象。

**修复定性升级**：0.51 CUDA prep 的变换结构缺口（distortion-off
时无 传感器→base_link 变换级），修复 = 0.53 重构版或为 0.51 prep
补变换级（上游级改动）。TF-miss else 分支保留（真 TF-miss 场景
的兜底加固）。票名保留 historic, 缺陷主体以本节为准。

**POC 终版判定不变**：性能 3.8× 实证成立；正确性受阻于该结构
缺口；GPU 迁移 P1 长期档（与 0.53 绑定）。
