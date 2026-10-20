#include "command_0151.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{

Command_ACU1_0151::Command_ACU1_0151()
{
    Reset();
}


// 数据范围限制
Command_ACU1_0151* Command_ACU1_0151::steering_angle_request(double angle)
{
    if (angle > 600.0)
    {
        angle = 600.0;
    }
    else if (angle < -600)
    {
        angle = -600;
    }
    m_req_steer_angle = angle;
    return this;
}

Command_ACU1_0151* Command_ACU1_0151::steering_speed_request(int speed)
{
    if (speed > 5000)
    {
        speed = 5000;
    }
    else if (speed < 0)
    {
        speed = 0;
    }
    m_req_steer_speed = speed;
    return this;
}
Command_ACU1_0151* Command_ACU1_0151::steering_control_state(SteerCtlState flag)
{

    
    m_steer_flag_ctl = flag;
    return this;
}


Command_ACU1_0151* Command_ACU1_0151::live_counter(int count)
{
    m_live_count = count;
    return this;
}

// UpdateData  开始移位解析
void Command_ACU1_0151::UpdateData(uint8_t* data)
{
    memset(data, 0, CAN_DATA_LENGTH);

    //ACU1_SteeringTargetAngle start bit:8 len:14
    uint32_t steer_angle_req = m_req_steer_angle * 10 + 600*10;
    uint8_t b1 = steer_angle_req & 0xff;
    uint8_t b2 = (steer_angle_req & 0x3f00) >> 8;
    
    apollo::drivers::canbus::Byte byte1(data + 1);
    apollo::drivers::canbus::Byte byte2(data + 2);
    byte1.set_value(b1, 0, 8);
    byte2.set_value(b2, 0, 6);
    
    // ACU1_SteeringTargetSpeed start bit:24 len:9
    //ACU2_SteeringSpeedRequest 24	9
    b1 = m_req_steer_speed & 0xff;
    b2 = (m_req_steer_speed & 0x0100) >> 8;
    apollo::drivers::canbus::Byte byte3(data + 3);
    apollo::drivers::canbus::Byte byte4(data + 4);
    byte3.set_value(b1, 0, 8);
    byte4.set_value(b2, 0, 1);



    //ACU2_SteeringControlState 56	2
    b1 = m_steer_flag_ctl & 0x03;
    apollo::drivers::canbus::Byte byte7(data + 7);
    byte7.set_value(b1, 0, 2);



    //ACU2_LiveCounter 60	4
    b1 = m_live_count & 0x0f;
    byte7.set_value(b1, 4, 4);
    //ACU2_Checksum 0 8
    uint8_t check_sum = 0;
    for (int i = 1; i < CAN_DATA_LENGTH; i++)
    {
        check_sum ^= data[i];
    }
    apollo::drivers::canbus::Byte byte0(data + 0);
    byte0.set_value(check_sum, 0, 8);
}

void Command_ACU1_0151::Reset()
{
    m_req_steer_angle = 0;
    m_req_steer_speed = 0;
    m_steer_flag_ctl = SteerCtlState::steer_control_state_Control_NoFlag;
    m_live_count = 0;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers