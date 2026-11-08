# camera_drive ROS2 发布修改说明

> ⚠️ **本文 ROS2 相关内容已迁移（2026-11-08）**：ROS2 发布功能已重构为标准功能包
> `src/eqm5_camera`（单节点、参数化 launch，见 `src/eqm5_camera/README.md` 与
> `docs/adr/0001-*.md`）；`./tztek_camera.sh ros2 ...` 降级为薄壳转发。
> 本文保留作为历史口径与 §6 遗留问题、§7 检查清单的权威记录（其中"pipeid 映射
> 未实证""raw 长稳停帧观察"两条仍未闭环，随迁至包 README 验收清单）。

> 用途：在**车机（aarch64）**上编译并启用 `camera_drive` 的 ROS2 图像发布，修改话题名与帧率，
> 并可选补齐 `camera_info` 以对接 Autoware 标定链路。
> 生成日期：2026-10-19　　代码基线：`eqm5_driver/camera_drive` @ 2025-09-19
> 说明：本文档对应的源码路径均以仓库根 `eqm5_driver/camera_drive/` 为起点。
>
> **章节导航**：§1 frame_id（必改）｜§2 话题名｜§3 帧率｜§4 补 CameraInfo（可选）｜
> §5 编译运行｜§6 遗留问题｜§7 检查清单｜修改⑤ raw 发布（单机直喂链路，2026-11-04 落地）

---

## 0. 前置结论（先看这个）

- 本仓库**能**直接发 ROS2，不需要 `eqm5_cam_v4l2`。选它的唯一硬优势是**带宽**：
  JPEG `CompressedImage` ≈ 200–400 KB/帧，而裸 `Image`（bayer_rggb12 / bgr8）≈ 4.1 MB/帧，
  7 路并发时 DDS 压力小一个数量级。
- 但它有明确短板：话题名硬编码、**不发布 `camera_info`**（§4 有补法）、帧率只能改硬件触发、
  7 路节点同名。

### 当前状态：还不能直接用

| 检查项 | 现状 |
|---|---|
| `demo/Makefile:31` `SUPPORT_ROS2` | `n`（关闭） |
| `demo/Makefile:32` `SUPPORT_JPEGENC` | `n`（关闭） |
| `demo/ros2_demo` 二进制 | **不存在**（`demo/` 下只有 2023-03-15 的 `camera_demo` / `init_demo` / `showimg_demo`） |
| `frame_id` | **未初始化内存**，见下方修改①（必改） |

> **2026-11-04 状态更新**：本节表格是文档初稿（2026-10-19）的历史快照。上表四项均已解决——
> 修改①②③④ 已落地（`./build.sh 4` 可产出 `demo/ros2_demo`），修改⑤ raw 发布也已落地（见文末）。

---

## 1. 修改①：修复 `frame_id` 未初始化（必改）

**性质是修 bug，不是调参数。** 现在 `frame_id` 是随机栈垃圾，Autoware TF 树会直接崩。

### 根因

`demo/inc/camera_publish.h:84` 声明成员：

```cpp
private:
    char m_szTopic[128];
```

ROS1 构造函数里**有**赋值（`demo/source/camera_publish.cpp:11-19`）：

```cpp
CCameraPublisher::CCameraPublisher(std::string name)
{
    strncpy(m_szTopic, name.c_str(), sizeof(m_szTopic));   // ← 只有 ROS1 分支有
    m_szTopic[sizeof(m_szTopic) - 1] = '\0';
    m_Publisher = m_nh.advertise<sensor_msgs::CompressedImage>(name, 2);
}
```

ROS2 构造函数里**没有**（`demo/source/camera_publish.cpp:79-86`）：

```cpp
CCameraPublisher::CCameraPublisher(std::string name)
 :rclcpp::Node("Image_publisher")
{
 m_Publisher = this->create_publisher<sensor_msgs::msg::CompressedImage>(name, 2);
}   // ← m_szTopic 全程未被写入
```

但发布时却拿它赋 `frame_id`（`demo/source/camera_publish.cpp:101`）：

```cpp
image_msg.header.frame_id = m_szTopic;   // ← 读未初始化的 128 字节栈内存
```

### 改法

编辑 `demo/source/camera_publish.cpp`，ROS2 构造函数内补两行：

```cpp
CCameraPublisher::CCameraPublisher(std::string name)
 :rclcpp::Node("Image_publisher")
{
    // 新增：保存话题名（ROS1 分支已有，ROS2 分支缺失导致 frame_id 读未初始化内存）
    strncpy(m_szTopic, name.c_str(), sizeof(m_szTopic));
    m_szTopic[sizeof(m_szTopic) - 1] = '\0';

 m_Publisher = this->create_publisher<sensor_msgs::msg::CompressedImage>(name, 2);
}
```

`<cstring>` 已由 `camera_publish.h:6` 的 `<bits/stdc++.h>` 覆盖，无需额外 include。

> 改完 `frame_id` 的值 = 话题名本身（如 `cam0/compressed`）。能用，但不符合 Autoware 惯例
> （TF 里通常是 `camera_01_optical_link`）。自己看图/录包无所谓；接标定链路时再按需调整。

---

## 2. 修改②：改话题名（想接 Autoware 才需要）

### 位置

`demo/source/mgr_camear_jpegenc.cpp:110-112`（ROS2 分支）：

```cpp
#elif SUPPORT_ROS2
	// 创建ROS2话题名称格式：cam<channel>/compressed
	char m_szTopic[128];
	snprintf(m_szTopic, sizeof(m_szTopic), "cam%d/compressed", m_dwChan);
	m_pRosPublisher = std::make_shared<CCameraPublisher>(m_szTopic);
#endif
```

`m_dwChan` 就是 pipeline 通道号（`tztek_camer_demo.cpp:136` 的 `pipeid`）。

### 改法示例

改成 Autoware 风格：

```cpp
	snprintf(m_szTopic, sizeof(m_szTopic),
	         "sensing/camera/camera_%02d/image/compressed", m_dwChan + 1);
```

得到话题：`/sensing/camera/camera_01/image/compressed` … `/sensing/camera/camera_07/image/compressed`

⚠️ **注意**：原代码是**相对名（无前导 `/`）**，在 root 命名空间下解析结果与写 `/` 等价。
但若节点被放进 namespace，两者会不同——保持全路径写法更安全。

⚠️ 同时注意：ROS1 分支（`:106`）也有一份同样的 `snprintf`。若以后要用 ROS1，需同步修改，
否则两边话题名不一致。

---

## 3. 修改③：改帧率

### camera_drive 只能改硬件触发，无法软件限流

可改的文件：`cfg/hb_j5dev.json`

| 字段 | 当前值 | 含义 |
|---|---|---|
| `global.trig_fps` | `[30]` | **硬触发频率**（整盘） |
| `port_N.fps` | `30` | 每路 sensor 模式帧率（如 `:77`、`:92`、`:107` …） |

改完后**必须重新初始化**才生效：

```bash
./tztek_camera.sh init
```

这是**相机真的跑慢**（硬件降速），不是软件丢帧。降速后链路负载、功耗同步下降。

### 如果需要「30fps 采集、10fps 发布」

camera_drive **当前代码做不到**，必须加丢帧逻辑。二选一：

- **简单做法**：在 `demo/source/mgr_camear_jpegenc.cpp` 的 `JpegEncCallBack`（`:9-56`）里
  加一个帧计数器，`if (++counter % 3 != 0) return;`（30→10fps 即每 3 帧发 1 帧）。
  缺点：只能整除降频，且不精确（编码回调触发时机不定）。
- **推荐做法**：照搬 `eqm5_cam_v4l2` 的 `FrameGate`（Bresenham 整数累加器）
  —— 见 `driver_dev_20261012/src/eqm5_cam_v4l2/include/eqm5_cam_v4l2/pure_logic.hpp:20-58`。
  该实现无浮点漂移，任意比例（30/25/20/15/12/10/8）长期均值精确等于 `min(cap, 30)`。
  可直接把该 header 拷进 `demo/inc/` 复用（它无 ROS 依赖，可直接编）。

---

## 4. 补充：发布 CameraInfo（可选，接 Autoware 标定链路时才需要）

### 4.1 为什么需要

camera_drive **完全不发布 `sensor_msgs/msg/CameraInfo`**。Autoware 的 rectify / 投影 / 标定链路
（`image_proc`、感知节点、`rviz` 的 Camera 面板）都靠它把像素坐标和三维点对应起来。
只看图 / 录包不需要；要接标定链路就是硬伤，必须补。

### 4.2 ⚠️ 关键坑：yaml 里的 `distortion_model` 字段不可信

7 份内参 yaml 的 `distortion_model:` 字段**全部写着 `plumb_bob`**，但 `eqm5_cam_v4l2`
是**按 D 的长度重新判定**的（`cam_v4l2_node.cpp:504-516`）：

| 相机 | `type` | D 系数个数 | **实际生效的 distortion_model** |
|---|---|---|---|
| camera_01 ~ 03 | pinhole | 8 | `rational_polynomial` |
| camera_04 ~ 07 | fisheye | 4 | `equidistant` |

即 yaml 字段是**过期的**，若照抄会让 Autoware 用错畸变模型做 rectify，结果是重影。
下面 §4.4 的表已按正确规则填好，**不要直接抄 yaml 里的字段**。

### 4.3 ⚠️ 关键坑：内参与相机的对应关系未实证

`m_dwChan` 是 pipeline 通道号（`tztek_camer_demo.cpp:136`），下面假设
`pipeid N ↔ camera_0(N+1)`。**这个映射目前是按序号猜的，未经实证**
（AGENTS.md「已知待回填参数」第一条就是它）。

**上车后必须验证**：逐个用手/布遮住物理镜头，看哪个话题 hz 归零，即确定该通道的真实位置；
然后把 `g_CamIntrinsics[]` 的行序调整到与实际一致。
验证方法与 `cameras_diff.yaml` 差异化 fps_cap 验证法相同（见 `FIELD_TEST_明天.md`）。

### 4.4 方案 A（推荐）：硬编码内参表，不引入新依赖

内参是**每台车固定**的标定值，vehicle_drive 也没有任何 yaml 配置机制
（只有 `hb_j5dev.json` 一个 json）。用一张静态表最省事：**不改 Makefile、不加解析器。**

#### 步骤 1：新增 `demo/inc/camera_intrinsics.h`

```cpp
#pragma once
// EQM5 相机内参表。
// 数据来源：driver_dev_20261012/src/eqm5_cam_v4l2/config/camera_0N_intrinsics.yaml
// ⚠ distortion_model 按 D 的长度判定（8→rational_polynomial, 4→equidistant），
//   NOT yaml 里的 distortion_model 字段（该字段全部写的是 plumb_bob，已过期）。
// ⚠ 行序 = pipeid，pipeid N 对应 camera_0(N+1)，该映射尚未实证，上车后须遮挡验证。
struct SCameraIntrinsics
{
    const char *distortion_model;
    double K[9];
    double D[8];
    int    nD;
};

static const SCameraIntrinsics g_CamIntrinsics[7] =
{
    /* pipeid 0 ← camera_01 (pinhole, D=8) */
    { "rational_polynomial",
      { 3666.662139287, 0.0, 995.234115212,
             0.0, 3667.087665095, 538.362731345,
             0.0, 0.0, 1.0 },
      { -8.053936293, -70.629753132, -0.000759326, -0.000371715,
         12.762810544, -7.848148805, -72.385173460, -0.195921572 }, 8 },

    /* pipeid 1 ← camera_02 (pinhole, D=8) */
    { "rational_polynomial",
      { 1016.833375084, 0.0, 958.791039926,
             0.0, 1016.673811723, 540.295955936,
             0.0, 0.0, 1.0 },
      { 21.764737345, 10.605688530, 0.000109116, 0.000022911,
         0.419898460, 22.164864235, 19.056614376, 2.646799224 }, 8 },

    /* pipeid 2 ← camera_03 (pinhole, D=8) */
    { "rational_polynomial",
      { 1015.909848474, 0.0, 958.504053760,
             0.0, 1015.711464119, 538.175342040,
             0.0, 0.0, 1.0 },
      { 22.753222788, 11.492423081, -0.000002896, 0.000013854,
         0.476525130, 23.156527576, 20.345939946, 2.935414533 }, 8 },

    /* pipeid 3 ← camera_04 (fisheye, D=4) */
    { "equidistant",
      { 517.6811052247, 0.0, 955.9771149060,
             0.0, 517.2565422596, 636.1519914084,
             0.0, 0.0, 1.0 },
      { 0.0950353054, -0.0111159965, -0.0079861141, 0.0016628194 }, 4 },

    /* pipeid 4 ← camera_05 (fisheye, D=4) */
    { "equidistant",
      { 516.8996968662, 0.0, 960.1485382560,
             0.0, 517.0972724762, 638.6219994760,
             0.0, 0.0, 1.0 },
      { 0.0950464380, -0.0112955968, -0.0078769231, 0.0016466558 }, 4 },

    /* pipeid 5 ← camera_06 (fisheye, D=4) */
    { "equidistant",
      { 518.1534203230, 0.0, 960.2593867022,
             0.0, 518.6262408708, 635.0820773757,
             0.0, 0.0, 1.0 },
      { 0.0950524853, -0.0103703677, -0.0088310856, 0.0019031119 }, 4 },

    /* pipeid 6 ← camera_07 (fisheye, D=4) */
    { "equidistant",
      { 517.7707867116, 0.0, 961.9296195959,
             0.0, 517.8676917172, 638.3109267856,
             0.0, 0.0, 1.0 },
      { 0.0943619776, -0.0112671909, -0.0075855092, 0.0015288286 }, 4 },
};
```

#### 步骤 2：改 `demo/inc/camera_publish.h`（ROS2 段，`:56-87`）

```cpp
#ifdef SUPPORT_ROS2
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"        // ← 新增
#include "camera_intrinsics.h"                    // ← 新增

class CCameraPublisher : public rclcpp::Node
{
public:
    CCameraPublisher(std::string name, int dwChan, int dwWidth, int dwHeight);  // ← 改签名
    ~CCameraPublisher();

    bool Publisher(struct timespec stTime, unsigned char *pData, int nDatalen);

private:
    char m_szTopic[128];
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr m_Publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr m_PubInfo;   // ← 新增
    sensor_msgs::msg::CameraInfo m_Info;                                   // ← 新增
};
#endif
```

#### 步骤 3：改 `demo/source/camera_publish.cpp`（ROS2 段，`:79-114`）

构造函数（**与修改① 的 strncpy 合并写，别改两遍**）：

```cpp
CCameraPublisher::CCameraPublisher(std::string name, int dwChan, int dwWidth, int dwHeight)
 :rclcpp::Node("Image_publisher")
{
    // 修改①：保存话题名（ROS1 分支已有，ROS2 分支缺失导致 frame_id 读未初始化内存）
    strncpy(m_szTopic, name.c_str(), sizeof(m_szTopic));
    m_szTopic[sizeof(m_szTopic) - 1] = '\0';

    m_Publisher = this->create_publisher<sensor_msgs::msg::CompressedImage>(name, 2);

    // ---- CameraInfo（方案 A）----
    if (dwChan < 0 || dwChan >= (int)(sizeof(g_CamIntrinsics) / sizeof(g_CamIntrinsics[0])))
    {
        RCLCPP_WARN(get_logger(), "chan %d out of intrinsics table range, camera_info disabled", dwChan);
        return;
    }
    // camera_info 话题：剥掉末尾的 "image/compressed" 两段，只保留 <base>，再拼 /camera_info
    // "sensing/camera/camera_01/image/compressed" → "sensing/camera/camera_01/camera_info"
    // 注意必须砍掉**两段**（第二个 '/'），只砍一段会得到 .../image/camera_info（错误）
    char infoTopic[128];
    const char *last  = strrchr(m_szTopic, '/');
    const char *last2 = NULL;
    for (const char *p = m_szTopic; (p = strchr(p, '/')); ++p) {
        if (p != last) { last2 = p; }
    }
    if (last2 == NULL) {
        RCLCPP_WARN(get_logger(), "topic '%s' has no <base>/image/compressed form, camera_info disabled",
                    m_szTopic);
        return;
    }
    snprintf(infoTopic, sizeof(infoTopic), "%.*s/camera_info", (int)(last2 - m_szTopic), m_szTopic);
    m_PubInfo = this->create_publisher<sensor_msgs::msg::CameraInfo>(infoTopic, 2);

    const SCameraIntrinsics & in = g_CamIntrinsics[dwChan];
    m_Info.distortion_model = in.distortion_model;
    m_Info.k.assign(in.K, in.K + 9);
    m_Info.d.assign(in.D, in.D + in.nD);
    m_Info.r.assign({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
    // p 留空（不去畸变），消费方用 K/D 自行投影 —— 同 eqm5_cam_v4l2
    m_Info.height = (uint32_t)dwHeight;
    m_Info.width  = (uint32_t)dwWidth;
    m_Info.header.frame_id = m_szTopic;   // 与图像同一 frame_id

    // 内参标定分辨率 vs 实际出流分辨率，不一致说明表配错了相机
    if (dwWidth != 1920 || dwHeight != 1080)
    {
        RCLCPP_WARN(get_logger(),
            "chan %d intrinsics calibrated 1920x1080 but stream %dx%d, K may be wrong",
            dwChan, dwWidth, dwHeight);
    }
    RCLCPP_INFO(get_logger(), "chan %d camera_info %s model=%s fx=%.1f cx=%.1f",
                dwChan, infoTopic, in.distortion_model, in.K[0], in.K[2]);
}
```

`Publisher()` 里，在 `m_Publisher->publish(image_msg);`（`:110`）**之前**插入
——先 info 后 image，与 `eqm5_cam_v4l2` 的顺序一致（`cam_v4l2_node.cpp:745-748`）：

```cpp
    // ---- CameraInfo：与图像同一时间戳 ----
    if (m_PubInfo)
    {
        m_Info.header.stamp = image_msg.header.stamp;
        m_PubInfo->publish(m_Info);
    }

    m_Publisher->publish(image_msg);
```

#### 步骤 4：改 `demo/source/mgr_camear_jpegenc.cpp`（`:110-112`）

传新参数（`m_dwWidth` / `m_dwHeight` 该类已有，见 `:64` 构造函数）：

```cpp
#elif SUPPORT_ROS2
	// 创建ROS2话题名称格式：cam<channel>/compressed
	char m_szTopic[128];
	snprintf(m_szTopic, sizeof(m_szTopic), "sensing/camera/camera_%02d/image/compressed", m_dwChan + 1);
	m_pRosPublisher = std::make_shared<CCameraPublisher>(m_szTopic, m_dwChan, m_dwWidth, m_dwHeight);
#endif
```

> ⚠️ ROS1 分支（`:106`）保持原样不动 —— 它调的是单参构造函数。若日后要同步，
> ROS1 那边也需把 `distortion_model` 写成 `"plumb_bob"`（ROS1 老版本只认这五种模型，
> 且 `rational_polynomial` 需 OpenCV 4.x 支持）。

### 4.5 方案 B（备选）：用 yaml-cpp 读现成 yaml

若你希望内参**不写死在代码里**，可改读 `config/camera_0N_intrinsics.yaml`。
代价是要动 `Makefile`：

```makefile
CFLAGS += -I /usr/include
LDFLAGS += -lyaml-cpp
```

并把 §4.4 步骤 1 的查表换成 `YAML::LoadFile` + `root["K"].as<std::vector<double>>()`，
逻辑完全照搬 `cam_v4l2_node.cpp:480-529`（含 K 长度校验、分辨率不符告警）。

**yaml-cpp 是 AGENTS.md 白名单里允许的依赖**，车机上应有。
但对本项目（内参每台车固定）而言属于过度设计，除非你经常换标定，否则推荐方案 A。

### 4.6 验证 CameraInfo

```bash
ros2 topic list | grep camera_info
ros2 topic echo /sensing/camera/camera_01/camera_info --once
# 检查项：
#   - distortion_model：camera_01~03 应为 rational_polynomial，camera_04~07 应为 equidistant
#   - k[0]≈fx、k[4]≈fy、k[2]≈cx、k[5]≈cy
#   - d 的长度：01~03 为 8，04~07 为 4
#   - header.frame_id 与图像话题的 frame_id 一致
ros2 topic hz /sensing/camera/camera_01/camera_info    # 与图像同频
```

### 4.7 Autoware 命名约定提醒

若要接 Autoware，`CompressedImage` 话题名须遵循 image_transport 约定：

| 用途 | 话题 |
|---|---|
| 压缩图像 | `/sensing/camera/camera_01/image/compressed` |
| 相机内参 | `/sensing/camera/camera_01/camera_info` |

即 `<base>/image/compressed` + `<base>/camera_info`，其中 `<base>` = `/sensing/camera/camera_01`。
§4.4 步骤 2 的 `infoTopic` 拼接逻辑已按此设计。**若你改了修改② 的话题名格式，
必须同步检查这个拼接结果**，否则 camera_info 会落到错误路径。

---

## 5. 编译与运行（车机上执行）

### 5.1 编译

```bash
cd <camera_drive>/demo
./build.sh 4        # 内部置 SUPPORT_JPEGENC=y + SUPPORT_ROS2=y，产出 ros2_demo
```

说明：
- 编译器是 `aarch64-linux-gnu-g++`（`Makefile:1`）→ **必须在车机上编译**
- `build.sh` 会先备份 `Makefile`（`Makefile.bak`），编译完自动还原（`build.sh:4,114`）
- ROS 版本按 `/proc/version` 自动选：JP5 → `/opt/ros/foxy`，JP6 → `/opt/ros/humble`
  （`Makefile:88-99`）
- `TZTEK_V4L2_DMA=y` 依赖 Tegra 自带的 `libnvbufsurface` / `libnvbufsurftransform`（`Makefile:43-46`）

编译成功后应看到 `demo/ros2_demo`。

### 5.2 运行

```bash
cd <camera_drive>
./tztek_camera.sh ros2 15
```

- `15` = `0b1111` → 启用 0/1/2/3 号相机（`tztek_camera.sh:54-58`）
- 该函数（`:112-138`）会 `chmod/chown /dev/video*`、`/dev/ttyTHS*` 后调 `./demo/ros2_demo <mask>`
- 帮助：`./tztek_camera.sh -h`

### 5.3 验证

```bash
ros2 topic list | grep compressed     # 确认话题已出现
ros2 topic hz /cam0/compressed        # 期望 ≈30.0 Hz（相对名解析后的实际全名）
ros2 topic echo /cam0/compressed --once --field header.frame_id   # 确认修改①生效，非乱码
ros2 topic bw  /cam0/compressed       # 看实际带宽
```

---

## 6. 顺带发现的问题（本次未改，按需处理）

1. **7 路节点重名**：`camera_publish.cpp:80` 所有相机都用 `rclcpp::Node("Image_publisher")`。
   ROS2 下同名节点会互相顶掉并告警。建议改成 `snprintf` 拼节点名，如
   `rclcpp::Node(std::string("Image_publisher_") + std::to_string(m_dwChan))`。

2. **发布在硬件编码回调线程内**：`mgr_camear_jpegenc.cpp:42-43` 直接在 `JpegEncCallBack`
   里 `publish()` + `spin_some()`。
   `eqm5_cam_v4l2` 的实测记录（`driver_dev_20261012/src/eqm5_cam_v4l2/src/cam_v4l2_node.cpp:194-196`）
   明确警告：**在这套 tztek/max9296 硬件上，采集线程内做 memcpy+DDS 发布会导致 tegra VI
   overrun 后静默停帧，7 路中 5 路在第 8~9 秒停滞**。JPEG 体积小不易触发，但架构同源，
   建议观察是否长时间稳定。

3. **仓库多份拷贝**：AGENTS.md 指定的正式存放地 `Autoware_tools/eqm5_drivers_ws/src/`
   **当前不存在**。`eqm5_cam_v4l2` 现有三份：
   - `driver_fixed/eqm5_cam_v4l2`（10-13 17:13，最新，采集段已改 GStreamer nvvidconv 出 bgr8；
     其 `README.md` 仍写 bayer_rggb12 **已过期**；`debug_view.launch.py` 被改成 `.bak`）
   - `driver_dev_20261012/src/eqm5_cam_v4l2`（10-13 14:32）
   - `version_1013/eqm5_cam_v4l2`（10-13 10:09，与上一条 **md5 完全相同**）

   → 若决定继续用 `eqm5_cam_v4l2`，需先确定以哪份为准并同步回 AGENTS.md 指定位置。

---

## 7. 检查清单

上车前确认：

**必做**

- [ ] 修改①已应用（`camera_publish.cpp` ROS2 构造函数补 `strncpy`）
- [ ] 修改②的话题名已按需调整（`mgr_camear_jpegenc.cpp:111`）
- [ ] 修改③的帧率已按需调整（`cfg/hb_j5dev.json`，改后重跑 `init`）
- [ ] `./build.sh 4` 成功产出 `demo/ros2_demo`
- [ ] `./tztek_camera.sh ros2 <mask>` 能起来
- [ ] `ros2 topic hz` 达到目标帧率且**长时间稳定**（重点观察 10s 以后是否停帧）
- [ ] `frame_id` echo 出来是正常字符串

**若做了 §4 CameraInfo**

- [ ] `camera_intrinsics.h` 已新增，`g_CamIntrinsics[]` 7 行齐全
- [ ] `camera_publish.h` 加了 `camera_info.hpp` include、`m_PubInfo`、`m_Info`
- [ ] `camera_publish.cpp` 构造函数已改 4 参签名，ROS1 分支**未被动过**
- [ ] `Publisher()` 中 camera_info 与图像**同一时间戳**、且 info 先发
- [ ] `distortion_model`：01~03 = `rational_polynomial`，04~07 = `equidistant`
- [ ] camera_info 话题路径 = `<base>/camera_info`，与修改② 的话题名格式一致
- [ ] **遮挡验证过 pipeid ↔ 物理位置映射**，并按实测调整了 `g_CamIntrinsics[]` 行序

**若用修改⑤ raw 发布（`ros2 <mask> <fps> raw`）**

- [ ] `ros2_demo` 为**落地本仓 raw 改动后**重编的车机产物（x86 开发机不可编 aarch64）
- [ ] `ros2 topic hz /sensing/camera/camera_01/image_raw` 达到目标帧率且**长时间稳定（>60s，重点观察第 8~10s 是否 tegra VI 停帧）**
- [ ] `ros2 topic echo /sensing/camera/camera_01/image_raw --once --field encoding` = `rgb8`
- [ ] `camera_info` 与图像同频、同 `frame_id`（camera_0N_optical_link）
- [ ] Autoware 侧切换清单（见修改⑤末节）已执行：解压链退场、image_raw0..2 重映射、point_project_to_unrectified_image=true、CycloneDDS SHM
- [ ] 带宽实测：`ros2 topic bw` 三路合计在预期内（10fps × ~6MB ≈ 190MB/s）

---

## 附：选择依据速查

| 场景 | 建议 |
|---|---|
| 只看图 / 录包 / 低带宽场景 | **camera_drive 够用**，修好①即可 |
| 要接 Autoware 标定链路（需 CameraInfo） | 按 §4 补 CameraInfo 发布（方案 A 硬编码表，不加依赖），否则用 eqm5_cam_v4l2 |
| 需要「高采集率 + 低发布率」 | camera_drive 需**加丢帧代码**（见 §3）；eqm5_cam_v4l2 有现成 `fps_cap` |
---

## 时间戳常数补偿 CAMERA_STAMP_OFFSET_NS（授时票 03）

**是什么**：`camera_publish.cpp` 新增环境变量 `CAMERA_STAMP_OFFSET_NS`（整数
纳秒，**默认 0 = 不补偿，与历史行为完全一致，回滚只需 unset**）。正值把发布
时间戳整体后移（晚），负值整体前移（早）；`camera_info` 与图像同戳随之平移。
实现见 `camera_publish.cpp` 文件头 `apply_stamp_offset()`（ROS1/ROS2 两分支
共用，定义在条件编译之外）。

**为什么**：相机戳来自设备采集时刻，曝光→打戳存在固定延迟；多传感器融合时
按标定值做常数补偿即可与 IMU/雷达对齐（全车时基关系见
`docs/ins570d-授时与时基统一方案.md`）。

**怎么标**（有激励的行驶数据即可，窗口内不要跨授时步进）：

```bash
source /opt/ros/humble/setup.bash
python3 camera_drive/tools/calib_camera_latency.py <录包目录> \
    [--cameras camera_01,camera_02]        # 缺省自动检测全部相机
# 方法: 帧间运动能量 × IMU 角速度互相关; 输出每路 L(ms) 与现成的
# CAMERA_STAMP_OFFSET_NS 取值, ρ<0.15 或检测到窗口内时钟步进会标"不可信"
```

**怎么用**：

```bash
export CAMERA_STAMP_OFFSET_NS=-35500000   # 以标定输出为准（此处 L=+35.5ms 示例）
./tztek_camera.sh ros2 223 10             # 环境变量会被 demo 进程继承
```

**验证**：设为 X 后 `ros2 topic echo --once /sensing/camera/camera_01/image/compressed
--field header.stamp` 应整体平移 X；录包前后对比相机−IMU 戳差应平移 X。
改后需在车机重编（`./build.sh 4`，x86 开发机不可编）。

---

## 修改⑤：raw 发布（单机直喂链路，2026-11-04 落地）

**解决什么**：车上只有一台机器、相机链路是 GMSL。原架构（驱动发 JPEG `CompressedImage`
→ Autoware 侧 5 路解压 ≈1.2 核 @8×1080p → 假 rect 发布）是为「驱动机 + 感知机」双机设计
的近似链；单机下驱动直接发 raw，省掉整条解压链的 CPU 和一跳 JPEG 有损压缩/解码延迟，
且图像内容不再受 JPEG 压缩质量影响。

**与修改①~④ 的关系**：全部共存。JPEG 链路原样保留（缺省行为不变），raw 是运行时选项——
`./tztek_camera.sh ros2 <mask> <fps> jpeg` 与历史行为逐字节一致；加第 3 参 `raw` 才走 raw。

### 实现（文件清单）

| 文件 | 内容 |
|---|---|
| `demo/inc/camera_publish.h` + `demo/source/camera_publish.cpp`（ROS2 段） | 新增 `CRawImagePublisher`：发布 `/sensing/camera/camera_0N/image_raw`（`encoding=rgb8`）+ `<base>/camera_info`；内参表、frame_id（`camera_0N_optical_link`）、`apply_stamp_offset` 与压缩链路同款 |
| `demo/inc/mgr_camera_raw.h` + `demo/source/mgr_camear_raw.cpp` | 新增 `CMgrCameraRaw`：采集回调只做 YUY2→I420 拷贝入 **2 槽预分配帧池**；I420→rgb8 转换与 DDS 发布在**独立发布线程**；复用 `FrameGate` fps_cap（限流丢帧发生在拷贝前）；池满丢采集新帧（延迟上限 ≈2 采集周期） |
| `demo/inc/mgr_camera.h` + `demo/source/mgr_camear.cpp` | `CCameraMgr` 按运行模式二选一创建 jpeg/raw 句柄；回调按句柄是否为空分发 |
| `demo/source/tztek_camer_demo.cpp` | 第 3 参 `raw\|jpeg`（缺省 jpeg）；`-h` 补说明 |
| `tztek_camera.sh` | `param4` 透传 + 用法文案 |

**关键设计（为什么这么做）**：

1. **发布不在采集线程**（§6.2 遗留问题的正面解决）：eqm5_cam_v4l2 实测记录——采集线程内
   memcpy+DDS 发布会拖垮 tegra VI 后**静默停帧**（7 路中 5 路在第 8~9 秒停滞）。raw 4~6MB/帧
   的 DDS 序列化远比 JPEG 重，绝不能留在采集回调里。本实现采集回调只剩 YUY2→I420 拷贝
   （与 JPEG 链的 Save 同量级，实测已稳定），转换+发布在独立线程。
2. **编码 rgb8**：与现解压链喂给模型的编码一致（`eqm5_camera_decompress.launch.py` 输出
   `rgb8`）——消费端零改动，且"未矫正图当矫正图用"的近似等级不变（原本就是未矫正图）。
   转换链 YUY2→I420→`libyuv::I420ToRAW`（RAW=内存序 R,G,B），两步都走 libyuv SIMD，
   不引入新依赖（`-lyuv` 在 JPEGENC 构建里本就链接）。
3. **帧池 2 槽 + 池满丢帧**：V4L2 DMA 缓冲仅 2 块且 QBUF 立即归还，回调必须拷走数据；
   发布线程偶发滞后时丢采集侧新帧，保证已入队帧的时序与延迟上界。
4. **Makefile 零改动**：raw 代码仅在 `SUPPORT_JPEGENC && SUPPORT_ROS2` 下编译（libyuv、
   `sensor_msgs` 链接本就存在），其余构建组合（纯/jpegenc/rtsp）源码级验证不受影响。
5. **与压缩发布器的代码重复是有意保留**：`CRawImagePublisher` 与 `CCameraPublisher` 的
   内参填充/camera_info 派生/发布顺序逻辑重复（评审已标注）。不提取公共辅助的原因：
   JPEG 路径是已上车认证的冻结路径，本改造不碰它；待 raw 链车机验证通过后再合并收敛。
6. **QoS 与 SHM 强耦合**：raw 发布 QoS 与压缩链路同款（默认 reliable、depth 2）。
   6MB 帧分片在无共享内存的 UDP 回环下可能反压发布线程（表现为池满丢帧、实际帧率
   低于 cap）——**先确认第 5 条 SHM 配置生效**（`ros2 topic bw` 无回环 UDP 中断增长），
   仍异常再考虑改 best_effort/加大 depth。

### 用法（车机）

```bash
cd <camera_drive>/demo && ./build.sh 4     # 车机重编（raw 代码已含在内）
cd ..
./tztek_camera.sh ros2 11 10 raw           # 3 检测相机（camera_01/02/04，掩码 11=0b1011）
                                           # 10fps 上限，raw rgb8
./tztek_camera.sh ros2 15 10               # 缺省 jpeg，行为与历史完全一致（录包用）
```

**改动车机重编前的开发机自检**：`bash demo/syntax_check.sh` —— 全源码 × 5 种宏组合
`-fsyntax-only`（x86 经 autoware 容器跑，先兜语法/头文件层错误；真编仍仅限车机）。

带宽参考：rgb8 1080p ≈ 6.2MB/帧，3 路 10fps ≈ **190MB/s**（单机回环）。

### Autoware 侧切换清单（启用 raw 时一次性，未执行前别上车切换）

1. **解压链退场**：不再拉起 `eqm5_camera_decompress.launch.py`（phase6 脚本感知侧车）；
   ⚠️ 切换后新旧话题并存期切勿同时跑解压链与 raw（`image_raw` 话题名会双发冲突——
   解压链的红绿灯输出版本就叫 `/sensing/camera/camera_0N/image_raw`）。
2. **ROI 检测输入重映射**：`eqm5_autoware/src/autoware_launch/autoware_launch/launch/
   components/tier4_perception_component.launch.xml` 的 `image_raw0..2` 三个 arg 从
   `/sensing/camera/camera_0N/image_rect_color` 改为 `/sensing/camera/camera_0N/image_raw`
   （该文件是唯一的输入切换点）。
3. **红绿灯零改动**：TL 链路输入本来就叫 `image_raw`，直连即可（camera_04/02 在掩码 11 内）。
4. **融合按未矫正图投影**：`autoware_launch/config/perception/object_recognition/detection/
   image_projection_based_fusion/fusion_common.param.yaml` 开 `point_project_to_unrectified_image: true`
   （该文件带 `{OVERRIDE}` 注记约定，与 rois_timestamp_offsets 同文件，标注来源与日期）。
5. **CycloneDDS SHM**（190MB/s 走回环必配，否则 UDP 回环占 CPU）：

   ```xml
   <!-- CYCLONEDDS_URI 指向的配置中追加 -->
   <CycloneDDS><Domain>
     <SharedMemory><Enable>true</Enable><Locator><DomainId>0</DomainId></Locator></SharedMemory>
   </Domain></CycloneDDS>
   ```

   依赖 iceoryx 服务（`iceoryx_posh_runtime`；ROS2 humble 的 rmw_cyclonedds 自带），
   车机启用后 `ros2 topic bw` 应显示发布/订阅内存共享生效（无回环 UDP 中断增长）。
6. **camera_info 消费方核对**：raw 的 camera_info 是未矫正内参（P 空、K/D 齐全），
   与解压链时代的发布一致；接入真实 rectify 节点时按 §4.2 的畸变模型表走。

### 验证命令（车机，raw 起来后）

```bash
ros2 topic hz /sensing/camera/camera_01/image_raw        # 目标帧率且长时间稳定（>60s）
ros2 topic echo /sensing/camera/camera_01/image_raw --once --field encoding   # rgb8
ros2 topic bw /sensing/camera/camera_01/image_raw        # 单路 ≈60MB/s @10fps
ros2 topic hz /sensing/camera/camera_01/camera_info      # 与图像同频
```
