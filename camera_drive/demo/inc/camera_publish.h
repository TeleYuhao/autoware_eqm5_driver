#pragma once
#include <chrono>
#include <memory>
#include <string>
#include <unistd.h>
#include <bits/stdc++.h>

#ifdef SUPPORT_ROS1
#include "ros/ros.h"
#include "sensor_msgs/CompressedImage.h"

/**
 * @class CCameraPublisher
 * @brief ROS1图像发布器类，用于发布压缩图像消息
 *
 * 此类封装了ROS1的压缩图像发布功能，简化了图像数据的发布过程
 */
class CCameraPublisher
{
public:
    /**
     * @brief CCameraPublisher 构造函数
     *
     * 使用给定的话题名称创建图像发布器
     *
     * @param name 话题名称（如"cam0/compressed"）
     */
    CCameraPublisher(std::string name);

    /**
     * @brief CCameraPublisher 类的析构函数
     *
     * 释放资源，清理ROS相关对象
     */
    ~CCameraPublisher();

    /**
     * @brief 发布压缩图像消息
     *
     * 将图像数据封装为ROS消息并发布到指定话题
     *
     * @param stTime 图像时间戳
     * @param pData 图像数据指针
     * @param nDatalen 图像数据长度
     * @return 成功发布返回true，否则返回false
     */
    bool Publisher(struct timespec stTime, unsigned char *pData, int nDatalen);

private:
    char m_szTopic[128];            ///< 话题名称
    ros::Publisher m_Publisher;     ///< ROS发布者对象
    ros::NodeHandle m_nh;           ///< ROS节点句柄
};
#endif

#ifdef SUPPORT_ROS2
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "camera_intrinsics.h"

/**
 * @class CCameraPublisher
 * @brief ROS2图像发布器类，用于发布压缩图像消息及CameraInfo
 *
 * 此类封装了ROS2的压缩图像发布功能，并按Autoware约定同步发布camera_info
 */
class CCameraPublisher : public rclcpp::Node
{
public:
    /**
     * @brief CCameraPublisher 构造函数
     *
     * @param name 话题名称（<base>/image/compressed 形式，camera_info 话题由它派生）
     * @param dwChan 相机序号（配置全部端口升序排名，0起；用于内参查表与节点命名）
     * @param dwWidth 出流图像宽（写入 camera_info.width）
     * @param dwHeight 出流图像高（写入 camera_info.height）
     */
    CCameraPublisher(std::string name, int dwChan, int dwWidth, int dwHeight);

    /**
     * @brief CCameraPublisher 类的析构函数
     */
    ~CCameraPublisher();

    bool Publisher(struct timespec stTime, unsigned char *pData, int nDatalen);

private:
    char m_szTopic[128];            ///< 话题名称
    char m_szFrameId[64];           ///< frame_id（camera_0N_optical_link，图像与camera_info共用）
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr m_Publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr m_PubInfo; ///< camera_info发布者（构造失败时为空）
    sensor_msgs::msg::CameraInfo m_Info;                                  ///< 预填好的内参消息
};

/**
 * @class CRawImagePublisher
 * @brief ROS2 raw 图像发布器类，用于发布未压缩 rgb8 图像及 CameraInfo
 *
 * raw 直喂链路用：话题 <base>/image_raw（encoding=rgb8），camera_info 与
 * 压缩链路同款（camera_intrinsics.h 内参表）。rgb8 与现解压链
 * （jpeg 解码出 rgb8）喂给模型的编码一致，消费端零改动。
 * Publisher() 由 CMgrCameraRaw 的独立发布线程调用，不在采集回调线程。
 */
class CRawImagePublisher : public rclcpp::Node
{
public:
    /**
     * @brief CRawImagePublisher 构造函数
     *
     * @param name 话题名称（<base>/image_raw 形式，camera_info 话题由它派生）
     * @param dwChan 相机序号（配置全部端口升序排名，0起；用于内参查表与节点命名）
     * @param dwWidth 出流图像宽（写入 camera_info.width）
     * @param dwHeight 出流图像高（写入 camera_info.height）
     */
    CRawImagePublisher(std::string name, int dwChan, int dwWidth, int dwHeight);

    /**
     * @brief CRawImagePublisher 类的析构函数
     */
    ~CRawImagePublisher();

    /**
     * @brief 发布 raw 图像消息（rgb8）
     *
     * @param stTime 图像时间戳
     * @param pData rgb8 数据指针
     * @param nDatalen 图像数据长度
     * @return 成功发布返回true，否则返回false
     */
    bool Publisher(struct timespec stTime, unsigned char *pData, int nDatalen);

private:
    char m_szTopic[128];            ///< 话题名称
    char m_szFrameId[64];           ///< frame_id（camera_0N_optical_link，图像与camera_info共用）
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr m_Publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr m_PubInfo; ///< camera_info发布者（构造失败时为空）
    sensor_msgs::msg::CameraInfo m_Info;                                  ///< 预填好的内参消息
};
#endif