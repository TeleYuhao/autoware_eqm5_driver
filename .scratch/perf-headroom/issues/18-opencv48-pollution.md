# 票 18: /lib OpenCV 4.8 污染 — roi_cluster_fusion 段错误根因与 32 包重编

- created: 2026-11-08
- status: 重编验证中
- labels: ready-for-agent

## 现象史

- v9-v15(票 17 期间): `use_camera_lidar_fusion:=true` 时
  `roi_cluster_fusion_node`(独立进程) SIGSEGV(-11) 必现, 数据到达期, 死前无日志。
  当时归因"CameraProjection + camera_02 有理畸变内容"——**归因错误**(无 gdb 证据)。
- 融合链保持 false 隔离(票 17 生产决策的一部分)。

## 2026-11-08 gdb attach 破案

- 台架 `/tmp/bench_fusion_attach.sh`: attach `roi_cluster_fusion_node`,
  SIGSEGV 首发帧 = `image_geometry::PinholeCameraModel::projectPixelTo3dRay`
  (执行器线程, 纯算术函数崩 = 更早的内存破坏症状)。
- 最小独立复现(`/tmp/cproj_repro/`, CMake + libautoware_image_projection_based_fusion):
  **任何 CameraProjection 构造必崩**, 与相机内容无关(camera_01/02 K、
  rational/plumb_bob、D 全零均崩), 与 ROS 运行时无关(单线程裸进程)。
- `ldd libautoware_image_projection_based_fusion.so`: DT_NEEDED 同时含
  `/lib/libopencv_{core,imgproc,calib3d,imgcodecs,features2d,flann}.so.408`
  (= OpenCV **4.8.0**) 与系统 `4.5d` → **同进程双 OpenCV**。
- 根因链: `/lib`(=/usr/lib) 存在一整套 4.8.0(2023-08-29 手拷, 无 dpkg 归属,
  疑厂商 SDK 捆绑; `camera_drive` ros2_demo 等厂商二进制的运行时依赖) →
  链接器搜索 `/lib` 先于 multiarch → 0.53.2 全量构建(票 16)把 ~32 个用
  OpenCV 的包静默链到 4.8 → 与 ROS 4.5d 库互传 cv 类型 → 堆破坏。
  构造函数 `stp xzr, xzr, [x8]` 的 x8 返回槽落进只读库页是破坏的显影点。

## 污染面审计(重编前)

`for f in $(find /home/autoware/install -name "*.so" -type f); do readelf -d "$f" | grep -q "libopencv_.*\.so\.408" && echo $f; done`
→ **37 个库 / 32 个包**: image_projection_based_fusion、cuda_blackboard、
tensorrt_yolox、TLR 全家(classifier/fine_detector/map_based_detector/
occlusion_predictor/pipeline/visualization)、behavior_velocity 三模块、
shape_estimation、compare_map_segmentation、costmap_generator、
pointcloud_preprocessor(CPU)、image_transport_decompressor、bytetrack、
bevfusion/streampetr/tensorrt_bevdet/vad/classifier、perception_utils、…

## 处置(2026-11-08, 含第一轮无效的教训)

4.8 污染是**三层**的, 只隔离 dev 符号链接不够(第一轮重编仍链 4.8):
1. **/usr/include/opencv4 头文件 = 4.8** — 编译期已污染;
2. **/usr/lib/cmake/opencv4 CMake config = 4.8** — find_package 解析到
   4.8 且用绝对路径直连 .so.408, 绕过 -l 搜索, 隔离 dev 链接无效;
3. /lib 无版本名 dev 符号链接 = 4.8(隔离至 /lib/cv48_dev_quarantine/)。

**恢复 4.5.4 工具链**(jammy 官方 deb 手术, apt 在线不可用时从
ports.ubuntu.com pool 直拉): libopencv-dev_4.5.4 + 全套
libopencv-*-dev_4.5.4 解包 → 替换 /usr/include/opencv4(4.8 头备份至
cv48_dev_quarantine/include_48)、恢复 multiarch cmake config 与 dev 链接、
废 /usr/lib/cmake/opencv4(→ cmake_48/)、补装运行时缺件 superres/videostab。
验证 `find_package(OpenCV)` → **4.5.4** ✓, 裸 image_geometry 调用 ✓。

**32 包重编×2**: 第一轮(工具链未净)无效——构建日志铁证
"libopencv_photo.so.4.5d ... may conflict with libopencv_photo.so.408"。
第二轮(工具链 4.5.4 后)日志 /tmp/rebuild_cv48_2.log。

⚠️ **审计命令陷阱**: symlink-install 下 install 库全是软链,
`find -type f` 会假阴性 0(第一轮验收误报归零)。正确写法:
`for f in $(find <install> -name "*.so"); do readelf -d "$f" 2>/dev/null | grep -q "libopencv_.*\.so\.408" && echo $f; done`
(readelf 跟随软链, 不加 -type f)。

## 验收门(2026-11-08 全部执行完毕)

- [x] 重编后审计污染 = 0(修正后的审计命令, 第三轮 BUILD_EXIT=0 32/32)
- [x] `/tmp/cproj_repro/repro` 构造 CameraProjection 不再崩: **ALL OK**
      (三组参数全过: c02K/c01K半值/c01K原值)
- [x] `/tmp/cproj_repro/build/bare` 裸 image_geometry 正常
- [x] 全栈 `use_camera_lidar_fusion:=true` 台架: roi_cluster_fusion_node
      存活(70s bag 数据后 ALIVE, 死因仅 4×vanjee 良性), **投影器初始化
      成功日志 ×3**("Camera projector initialization for ROI 0/1/2
      finished" ——历史必崩点正式消除)
- [x] 生产形态回归: concat 6.739Hz / 地面分割 6.276Hz(重编后晚段台架;
      当日早段 8.0/7.5Hz, 波动带内偏下, **出车批复核**); 死因仅 vanjee×4
- [x] 融合链复活评估: 崩溃已消除, **默认值暂保持 false**(一次出车只验
      一个变更; 输出链路端到端 hz 待下个台架确认后回 true)

## 附带收获: 空云率显著下降(机理待归因)

融合态窗口实测 **24-28/818 (~3.4%)**, 生产态窗口 **51/1430 (3.6%)** ——
历史记录 ~11%(171/240s)。与 32 包重编同期(传感链路经 cuda_blackboard
重编版), 差异远超波动; 探针 before_sync 侧输入快照全 null(类型匹配待修,
疑似 CudaPointCloud2), 单路归因未做。**空云根因调查(票 17 遗留项)数据面
大幅改善, 归因降级为低优先级**。
