# 票 20: TLR 整机接线补全 + 全栈统一内存预算

- created: 2026-11-08
- status: 已修复并全栈验证(演示态)
- labels: ready-for-agent

## 缺口: EQM5 入口从未挂 TLR 组件

`autoware_eqm5.launch.xml` 声明了全部 TLR 参数(相机命名空间/高精度检测/
map_based_detector 参数路径)却**从未 include component_traffic_light**——
0.51→0.53 迁移遗漏, 红绿灯识别在整机形态下从未启动过(fork 自带的
autoware.launch.xml 第 118 行有 include, 但整机入口是 eqm5 自有文件)。

## 修复

1. **入口接线**(7 commit 候选): launch_perception 组内补 include
   component_traffic_light.launch.xml, 传 data_path /
   use_high_accuracy_detection / input/pointcloud(遮挡预测输入=front raw)。
2. **地面分割内存池 1GB→256MB**
   (`autoware_ground_segmentation_cuda/config/cuda_scan_ground_segmentation_filter.param.yaml`
   末尾 max_mem_pool_size_in_byte): 全栈(融合 yolox TRT + TLR fine detector
   TRT + 分类器 ×2 + centerpoint TRT 同容器)时统一内存紧张
   (lfb 5×4MB, SWAP 5.7GB), 1GB 池申请失败 → cudaErrorDevicesUnavailable(46)
   → 节点构造崩溃。256MB 充裕(在飞缓冲 ~6MB/帧×若干)。

## 全栈验证(2026-11-08 演示态, 融合开+TLR 开, CUDA 链)

- 装载 24 节点 **0 异常**; roi_cluster_fusion / fine_detector /
  map_based_detector / occlusion_predictor / classifier 全列
- concat **7.25Hz**(四源健康后宽松窗口自然恢复) / 地分 7.1Hz /
  rois0(yolox) **6.87Hz** / **融合输出 8.65Hz**
- TLR 拓扑按相机命名空间(camera_02/04), debug 图=分类器裁剪灯板图;
  无整图叠框话题(0.53 拓扑与 0.51 的 debug/rois 不同), 识别结果走
  traffic_signals + 3D markers

## 出车批内存预算注意

全开形态(融合+TLR)下统一内存峰值再涨 ~4-5GB。出车前确认:
SWAP 足够(31408MB 上限已用 5.7GB)且无内存池超配; 若实车仍紧张,
下一候选 = 地分池 256MB→192MB 或 TLR 分类器 batch 减半。
RViz 不上车(车机无显示), 实际比演示态省 ~1-2GB。
