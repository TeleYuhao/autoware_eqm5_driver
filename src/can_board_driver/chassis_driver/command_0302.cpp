#include "command_0302.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{

Command_ACU2_0302::Command_ACU2_0302()
{
    Reset();
}

void Command_ACU2_0302::UpdateData(uint8_t* data)
{
    memset(data, 0, CAN_DATA_LENGTH);
    
    //ACU2_SteeringAngleRequest 8	14
    uint32_t steer_angle_req = m_req_steer_angle * 10 + 6000;
    uint8_t b1 = steer_angle_req & 0xff;
    uint8_t b2 = (steer_angle_req & 0x3f00) >> 8;
    
    apollo::drivers::canbus::Byte byte1(data + 1);
    apollo::drivers::canbus::Byte byte2(data + 2);
    byte1.set_value(b1, 0, 8);
    byte2.set_value(b2, 0, 6);
    //ACU2_SteeringSpeedRequest 24	9
    b1 = m_req_steer_speed & 0xff;
    b2 = (m_req_steer_speed & 0x0100) >> 8;
    apollo::drivers::canbus::Byte byte3(data + 3);
    apollo::drivers::canbus::Byte byte4(data + 4);
    byte3.set_value(b1, 0, 8);
    byte4.set_value(b2, 0, 1);
    //ACU2_SteeringControlState 56	2
    b1 = m_steer_ctrl_state & 0x03;
    apollo::drivers::canbus::Byte byte7(data + 7);
    byte7.set_value(b1, 0, 2);
    //ACU2_LiveCounter 60	4
    b1 = m_counter & 0x0f;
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

void Command_ACU2_0302::Reset()
{
    m_req_steer_angle = 0;
    m_req_steer_speed = 0;
    m_steer_ctrl_state = SteerCtrlState::_steering_control_state_No_Request;
    m_counter = 0;
}

//ACU2_SteeringAngleRequest	   start bit:8   len:14	factor:0.1	offset:-600	min:-600    max:600	  unit:deg
Command_ACU2_0302* Command_ACU2_0302::steering_angle_request(double req_steer_angle)
{
    if (req_steer_angle < -600.0)
    {
        req_steer_angle = -600.0;
    }
    else if (req_steer_angle > 600.0)
    {
        req_steer_angle = 600.0;
    }
    m_req_steer_angle = req_steer_angle;

    return this;
}
//ACU2_SteeringSpeedRequest	   start bit:24  len:9	factor:1	offset:0	min:0	    max:500	  unit:deg/s
Command_ACU2_0302* Command_ACU2_0302::steering_speed_request(int req_steer_speed)
{
    if (req_steer_speed < 0)
    {
        req_steer_speed = 0;
    }
    else if (req_steer_speed > 500)
    {
        req_steer_speed = 500;
    }
    m_req_steer_speed = req_steer_speed;
    
    return this;
}
//ACU2_SteeringControlState	   start bit:56  len:2	factor:1	offset:0	min:0	    max:3	  unit:
Command_ACU2_0302* Command_ACU2_0302::steering_control_state(SteerCtrlState req_ctrl_sts)
{
    m_steer_ctrl_state = req_ctrl_sts;
    return this;
}
//ACU2_LiveCounter	           start bit:60  len:4	factor:1	offset:0	min:0	    max:15	  unit:count
Command_ACU2_0302* Command_ACU2_0302::live_counter(int cnt)
{
    m_counter = cnt;
    return this;
}


}//namespace chassis
} //namespace canbus
} //namespace drivers