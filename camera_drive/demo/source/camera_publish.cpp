#include <cstdlib>
#include <time.h>   // struct timespec（辅助函数独立于 ROS 分支使用）

/**
 * @brief 时间戳常数补偿（授时票 03）
 *
 * 环境变量 CAMERA_STAMP_OFFSET_NS（整数纳秒，默认 0 = 不补偿，与历史行为
 * 完全一致，回滚安全）。正值把发布时间戳整体后移（晚），负值整体前移（早）；
 * camera_info 与图像同一时间戳，随之同步平移。
 * 取值来源：相机曝光→时间戳固定延迟标定，
 * 见 camera_drive/tools/calib_camera_latency.py（输出行会给出现成的值）。
 * 注意：本函数定义在 SUPPORT_ROS1/ROS2 两个条件块之外，两种构建都要能用。
 */
static struct timespec apply_stamp_offset(struct timespec t)
{
    const char *env = ::getenv("CAMERA_STAMP_OFFSET_NS");
    if (env == nullptr || env[0] == '\0') {
        return t;
    }
    long long ns = ::atoll(env);   // 非整数前缀时按前缀解析(如 "12abc"→12), 只写纯整数
    if (ns == 0) {
        return t;
    }
    long long nsec = (long long)t.tv_nsec + ns;
    t.tv_sec += (time_t)(nsec / 1000000000LL);
    t.tv_nsec = (long)(nsec % 1000000000LL);
    if (t.tv_nsec < 0) {           // 负偏移借位
        t.tv_nsec += 1000000000L;
        t.tv_sec -= 1;
    }
    return t;
}

#ifdef SUPPORT_ROS1
#include "../inc/camera_publish.h"

/**
 * @brief CCameraPublisher构造函数
 * 
 * 初始化ROS节点并创建图像发布者
 * 
 * @param name 话题名称
 */
CCameraPublisher::CCameraPublisher(std::string name)
{
    // 保存话题名称
    strncpy(m_szTopic, name.c_str(), sizeof(m_szTopic));
    m_szTopic[sizeof(m_szTopic) - 1] = '\0'; // 确保字符串终止
    
    // 创建CompressedImage类型发布者，队列大小为2
    m_Publisher = m_nh.advertise<sensor_msgs::CompressedImage>(name, 2);
}

/**
 * @brief CCameraPublisher析构函数
 * 
 * 清理资源，ROS1会自动管理大部分资源
 */
CCameraPublisher::~CCameraPublisher()
{
    // 析构函数（当前无资源需要显式释放，ROS1资源会自动管理）
}

/**
 * @brief 发布压缩图像消息
 * 
 * 将图像数据封装为ROS消息并发布
 * 
 * @param stTime 图像时间戳
 * @param pData 图像数据指针
 * @param nDatalen 图像数据长度
 * @return 总是返回true表示成功
 */
bool CCameraPublisher::Publisher(struct timespec stTime, unsigned char *pData, int nDatalen)
{
    // 时间戳常数补偿（见文件头 apply_stamp_offset 说明；默认 0 不改变行为）
    stTime = apply_stamp_offset(stTime);

    // 检查数据有效性
    if (pData == nullptr || nDatalen <= 0) {
        // ROS_WARN("Invalid image data: null pointer or zero length");
        return false;
    }
    
    // 创建压缩图像消息对象
    sensor_msgs::CompressedImage image_msg;
    
    // 填充消息头信息
    image_msg.header.stamp.sec = stTime.tv_sec;
    image_msg.header.stamp.nsec = stTime.tv_nsec;
    image_msg.header.frame_id = m_szTopic;

    // 配置图像数据参数
    image_msg.data.resize(nDatalen);
    image_msg.format = "jpeg";

    // 数据填充
    std::memcpy(&image_msg.data[0], pData, nDatalen);
    
    // 发布消息
    m_Publisher.publish(image_msg);
    
    // 输出调试信息
    // ROS_INFO("Published compressed image on %s, size: %d bytes", m_szTopic, nDatalen);

    return true;
}
#endif

#ifdef SUPPORT_ROS2
#include "../inc/camera_publish.h"

// 构造函数初始化ROS2节点、图像发布者和camera_info发布者
// name指定话题名称（<base>/image/compressed 形式），dwChan为pipeline通道号
CCameraPublisher::CCameraPublisher(std::string name, int dwChan, int dwWidth, int dwHeight)
 :rclcpp::Node(std::string("Image_publisher_") + std::to_string(dwChan))  // 节点名按通道区分，避免7路同名互顶
{
    // 保存话题名（缺失会导致frame_id读未初始化内存）
    strncpy(m_szTopic, name.c_str(), sizeof(m_szTopic));
    m_szTopic[sizeof(m_szTopic) - 1] = '\0';

    // frame_id 独立于话题名，用 Autoware 惯例的 optical link 名，与相机外参 TF 对应
    snprintf(m_szFrameId, sizeof(m_szFrameId), "camera_%02d_optical_link", dwChan + 1);

    // 创建CompressedImage类型发布者（队列深度2）
    m_Publisher = this->create_publisher<sensor_msgs::msg::CompressedImage>(name, 2);

    // ---- CameraInfo ----
    if (dwChan < 0 || dwChan >= (int)(sizeof(g_CamIntrinsics) / sizeof(g_CamIntrinsics[0])))
    {
        RCLCPP_WARN(get_logger(), "chan %d out of intrinsics table range, camera_info disabled", dwChan);
        return;
    }

    // camera_info 话题：剥掉末尾的 "image/compressed" 两段，得到 <base> 后拼 /camera_info
    // "sensing/camera/camera_01/image/compressed" → "sensing/camera/camera_01/camera_info"
    // 必须砍掉两段（倒数第二个'/'之前），只砍一段会得到 .../image/camera_info（错误）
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

    // 填充内参：k/r是定长数组（不能用assign），d是vector
    const SCameraIntrinsics & in = g_CamIntrinsics[dwChan];
    m_Info.distortion_model = in.distortion_model;
    for (int i = 0; i < 9; i++) {
        m_Info.k[i] = in.K[i];
    }
    m_Info.d.assign(in.D, in.D + in.nD);
    m_Info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    // p 留空（不做去畸变投影），消费方用 K/D 自行投影
    m_Info.height = (uint32_t)dwHeight;
    m_Info.width  = (uint32_t)dwWidth;
    m_Info.header.frame_id = m_szFrameId;   // 与图像同一 frame_id

    // 内参标定分辨率 vs 实际出流分辨率，不一致说明内参表配错了相机
    if (dwWidth != 1920 || dwHeight != 1080)
    {
        RCLCPP_WARN(get_logger(),
            "chan %d intrinsics calibrated 1920x1080 but stream %dx%d, K may be wrong",
            dwChan, dwWidth, dwHeight);
    }
    RCLCPP_INFO(get_logger(), "chan %d camera_info %s model=%s fx=%.1f cx=%.1f frame_id=%s",
                dwChan, infoTopic, in.distortion_model, in.K[0], in.K[2], m_szFrameId);
}

CCameraPublisher::~CCameraPublisher()
{
    // 析构函数（当前无资源需要显式释放，ROS2资源会自动管理）
}

bool CCameraPublisher::Publisher(struct timespec stTime, unsigned char *pData, int nDatalen)
{
    // 时间戳常数补偿（见文件头 apply_stamp_offset 说明；默认 0 不改变行为）
    stTime = apply_stamp_offset(stTime);

    // 创建压缩图像消息对象
    sensor_msgs::msg::CompressedImage image_msg;

    // 填充消息头信息
    image_msg.header.stamp.sec = stTime.tv_sec;        // 时间戳秒级部分（来自设备采集时间）
    image_msg.header.stamp.nanosec = stTime.tv_nsec;   // 时间戳纳秒级部分
    image_msg.header.frame_id = m_szFrameId;           // 坐标系标识（camera_0N_optical_link）

    // 配置图像数据参数
    image_msg.data.resize(nDatalen);                   // 预分配数据空间（精确匹配输入数据长度）
    image_msg.format = "jpeg";                         // 指定编码格式（固定为JPEG格式）

    // 数据填充与发布
    std::memcpy(image_msg.data.data(), (unsigned char *)pData, image_msg.data.size());

    // ---- CameraInfo 与图像同一时间戳，先发info后发image ----
    if (m_PubInfo)
    {
        m_Info.header.stamp = image_msg.header.stamp;
        m_PubInfo->publish(m_Info);
    }

    m_Publisher->publish(image_msg);

    return true; // 成功发布返回状态
}

// ---- CRawImagePublisher：raw 直喂链路（rgb8 + camera_info），发布线程调用 ----

// 构造函数：创建 image_raw 发布者与 camera_info 发布者
// name 为 <base>/image_raw 形式，camera_info 话题剥掉末尾一段得到 <base>/camera_info
// "sensing/camera/camera_01/image_raw" → "sensing/camera/camera_01/camera_info"
CRawImagePublisher::CRawImagePublisher(std::string name, int dwChan, int dwWidth, int dwHeight)
 :rclcpp::Node(std::string("Image_raw_publisher_") + std::to_string(dwChan))  // 节点名按通道区分，避免多路同名互顶
{
    // 保存话题名（缺失会导致frame_id读未初始化内存）
    strncpy(m_szTopic, name.c_str(), sizeof(m_szTopic));
    m_szTopic[sizeof(m_szTopic) - 1] = '\0';

    // frame_id 与压缩链路同款 optical link 名，与相机外参 TF 对应
    snprintf(m_szFrameId, sizeof(m_szFrameId), "camera_%02d_optical_link", dwChan + 1);

    // 创建raw图像类型发布者（队列深度2）
    m_Publisher = this->create_publisher<sensor_msgs::msg::Image>(name, 2);

    // ---- CameraInfo（与压缩链路共用 camera_intrinsics.h 内参表）----
    if (dwChan < 0 || dwChan >= (int)(sizeof(g_CamIntrinsics) / sizeof(g_CamIntrinsics[0])))
    {
        RCLCPP_WARN(get_logger(), "chan %d out of intrinsics table range, camera_info disabled", dwChan);
        return;
    }

    // camera_info 话题：剥掉末尾一段（image_raw）得 <base>，拼 /camera_info
    char infoTopic[128];
    const char *last = strrchr(m_szTopic, '/');
    if (last == NULL)
    {
        RCLCPP_WARN(get_logger(), "topic '%s' has no <base>/image_raw form, camera_info disabled",
                    m_szTopic);
        return;
    }
    snprintf(infoTopic, sizeof(infoTopic), "%.*s/camera_info", (int)(last - m_szTopic), m_szTopic);
    m_PubInfo = this->create_publisher<sensor_msgs::msg::CameraInfo>(infoTopic, 2);

    // 填充内参：k/r是定长数组（不能用assign），d是vector
    const SCameraIntrinsics & in = g_CamIntrinsics[dwChan];
    m_Info.distortion_model = in.distortion_model;
    for (int i = 0; i < 9; i++) {
        m_Info.k[i] = in.K[i];
    }
    m_Info.d.assign(in.D, in.D + in.nD);
    m_Info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    // p 留空（未矫正图，消费方按 K/D 投影；Autoware 侧配 point_project_to_unrectified_image=true）
    m_Info.height = (uint32_t)dwHeight;
    m_Info.width  = (uint32_t)dwWidth;
    m_Info.header.frame_id = m_szFrameId;   // 与图像同一 frame_id

    // 内参标定分辨率 vs 实际出流分辨率，不一致说明内参表配错了相机
    if (dwWidth != 1920 || dwHeight != 1080)
    {
        RCLCPP_WARN(get_logger(),
            "chan %d intrinsics calibrated 1920x1080 but stream %dx%d, K may be wrong",
            dwChan, dwWidth, dwHeight);
    }
    RCLCPP_INFO(get_logger(), "chan %d raw %s model=%s fx=%.1f cx=%.1f frame_id=%s",
                dwChan, infoTopic, in.distortion_model, in.K[0], in.K[2], m_szFrameId);
}

CRawImagePublisher::~CRawImagePublisher()
{
    // 析构函数（当前无资源需要显式释放，ROS2资源会自动管理）
}

bool CRawImagePublisher::Publisher(struct timespec stTime, unsigned char *pData, int nDatalen)
{
    // 数据有效性检查
    if (pData == nullptr || nDatalen <= 0) {
        return false;
    }

    // 时间戳常数补偿（与压缩链路同款，见文件头 apply_stamp_offset 说明；默认 0 不改变行为）
    stTime = apply_stamp_offset(stTime);

    // 创建raw图像消息对象
    sensor_msgs::msg::Image image_msg;

    // 填充消息头信息
    image_msg.header.stamp.sec = stTime.tv_sec;        // 时间戳秒级部分（来自设备采集时间）
    image_msg.header.stamp.nanosec = stTime.tv_nsec;   // 时间戳纳秒级部分
    image_msg.header.frame_id = m_szFrameId;           // 坐标系标识（camera_0N_optical_link）

    // 图像参数：rgb8，与现解压链喂给模型的编码一致（消费端零改动）
    image_msg.height = m_Info.height;
    image_msg.width  = m_Info.width;
    image_msg.encoding = "rgb8";
    image_msg.is_bigendian = false;
    image_msg.step = (uint32_t)m_Info.width * 3;

    // 数据填充（由发布线程传入已转换好的 rgb8 缓冲）
    image_msg.data.resize(nDatalen);
    std::memcpy(image_msg.data.data(), pData, image_msg.data.size());

    // ---- CameraInfo 与图像同一时间戳，先发info后发image ----
    if (m_PubInfo)
    {
        m_Info.header.stamp = image_msg.header.stamp;
        m_PubInfo->publish(m_Info);
    }

    m_Publisher->publish(image_msg);

    return true; // 成功发布返回状态
}
#endif
