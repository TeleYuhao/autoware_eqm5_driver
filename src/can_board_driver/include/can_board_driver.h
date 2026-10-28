// 2026-03 车机构建对应版本（依据 install 残留头文件还原，加 mutex 保护使能标志）
#include <iostream>
#include <array>
#include <mutex>
#include <thread>

#ifdef ROS2_FOUND
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/clock.hpp"
#else
#include "ros/ros.h"
#endif

#include "socket.h"

#ifdef ROS2_FOUND
#include "common_msgs_humble/msg/controllat.hpp"
#include "common_msgs_humble/msg/controllon.hpp"
#include "common_msgs_humble/msg/actuator.hpp"
#else
#include "common_msgs/controllat.h"
#include "common_msgs/controllon.h"
#include "common_msgs/actuator.h"
#endif

#include "CanbusDevice.h"

class CanBoardDriver {
  public:
    CanBoardDriver() = delete;
#ifdef ROS2_FOUND
    CanBoardDriver(rclcpp::Node::SharedPtr node);
#else
    CanBoardDriver(ros::NodeHandle& node, ros::NodeHandle& private_nh);
#endif
    virtual ~CanBoardDriver();
    void ProcessCan();
    ssize_t SendCanTxMsg(const uint8_t channel, const uint16_t id,
                         const uint8_t len, const uint8_t* data);

  private:

    void parse_channel_chassis(unsigned char *tbuff, int p_msgID, int p_len, uint8_t channel);

private:
#ifdef ROS2_FOUND
    void CbControllon(const common_msgs_humble::msg::Controllon::SharedPtr msg);
    void CbControllat(const common_msgs_humble::msg::Controllat::SharedPtr msg);
#else
  void CbControllon(const common_msgs::controllon::ConstPtr msg);
  void CbControllat(const common_msgs::controllat::ConstPtr msg);
#endif
  void ProcSendingCanMsg();

private:


    uint32_t index_;

    bool radar_calibration_mode_ = false;
    int m_control_mode = 0;
    // 只听不发：与原版驱动并跑对比时用，避免双发 0x301/302/303 冲突
    bool m_rx_only = false;

    //chassis part
#ifdef ROS2_FOUND
    rclcpp::Node::SharedPtr m_node;

    rclcpp::Subscription<common_msgs_humble::msg::Controllon>::SharedPtr sub_controllon;
    rclcpp::Subscription< common_msgs_humble::msg::Controllat>::SharedPtr sub_controllat;
    common_msgs_humble::msg::Actuator m_msg_actuator;
    common_msgs_humble::msg::Controllat m_msg_controllat;
    common_msgs_humble::msg::Controllon m_msg_controllon;
    rclcpp::Publisher<common_msgs_humble::msg::Actuator>::SharedPtr pub_actuator;
#else
    ros::Subscriber sub_controllon;
    ros::Subscriber sub_controllat;
    common_msgs::actuator m_msg_actuator;
    common_msgs::controllat m_msg_controllat;
    common_msgs::controllon m_msg_controllon;
    ros::Publisher pub_actuator;
#endif


    int m_control_take_over_flag; //0 system not taken over, in auto mode; 1 system taken over, in manual mode
    // 底盘未激活时网关屏蔽 BCM1_MainSwitch（恒0），首次见到=1 说明底盘已激活（自举完成）
    bool m_mainswitch_ever_active = false;

    //hongqi
    CanbusDevice *m_canbus = nullptr;
    std::string m_cancom;
    std::mutex m_mutex_take_over_flag;
};
