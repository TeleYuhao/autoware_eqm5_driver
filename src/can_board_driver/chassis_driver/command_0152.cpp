#include "command_0152.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{

Command_ACU2_0152::Command_ACU2_0152()
{
    Reset();
}

Command_ACU2_0152* Command_ACU2_0152::drive_Throttle_request(double throttle)
{
    if (throttle > 100)
    {
        throttle = 100;
    }
    else if (throttle < 0)
    {
        throttle = 0;
    }

    m_req_throttle = throttle;

    return this;
}

Command_ACU2_0152* Command_ACU2_0152::drive_control_state(DriveCtlState flag)
{

    
    m_drive_flag_ctl = flag;
    return this;
}



Command_ACU2_0152* Command_ACU2_0152::live_counter(int count)
{
    m_live_count = count;
    return this;
}

// UpdateData  开始移位解析
void Command_ACU2_0152::UpdateData(uint8_t* data)
{
    
    memset(data, 0, CAN_DATA_LENGTH);

    //ACU2_DrivingTargetThrottle start bit:24 len:10
    uint32_t throttle_req = m_req_throttle * 10;
    uint8_t b1 = throttle_req & 0xff;
    uint8_t b2 = (throttle_req & 0x1000) >> 8;
    
    apollo::drivers::canbus::Byte byte3(data + 3);
    apollo::drivers::canbus::Byte byte4(data + 4);
    byte3.set_value(b1, 0, 8);
    byte4.set_value(b2, 0, 2);
    




    //ACU2_SteeringControlState 56	2
    b1 = m_drive_flag_ctl & 0x03;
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

void Command_ACU2_0152::Reset()
{
    m_req_throttle = 0;

    m_drive_flag_ctl = DriveCtlState::drive_control_state_Control_NoReq;
    m_live_count = 0;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers