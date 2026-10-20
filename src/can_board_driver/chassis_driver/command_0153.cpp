#include "command_0153.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{

Command_ACU3_0153::Command_ACU3_0153()
{
    Reset();
}

Command_ACU3_0153* Command_ACU3_0153::drive_brake_request(double brake)
{
    if (brake > 10)
    {
        brake = 10;
    }
    else if (brake < 0)
    {
        brake = 0;
    }
    m_pressure_req = brake;
    return this;
}

Command_ACU3_0153* Command_ACU3_0153::brake_control_state(BrakeCtrlState brake_sts)
{
    m_brake_ctrl_sts = brake_sts;
    return this;
}

Command_ACU3_0153* Command_ACU3_0153::gear_control_state(GearCtrlState gear_sts)
{
    m_gear_ctrl_st = gear_sts;
    return this;
}

Command_ACU3_0153* Command_ACU3_0153::gear_request(GearRequest gear_req)
{
    m_gear_req = gear_req;
    return this;
}

Command_ACU3_0153* Command_ACU3_0153::epb_request(EPB_Request epb_req)
{
    m_epb_req = epb_req;
    return this;
}

   

Command_ACU3_0153* Command_ACU3_0153::live_counter(int count)
{
    m_live_count = count;
    return this;
}

// UpdateData  开始移位解析
void Command_ACU3_0153::UpdateData(uint8_t* data)
{
    
    memset(data, 0, CAN_DATA_LENGTH);

    //ACU3_BrakingTargetPressure start bit:24 len:10
    uint32_t throttle_req = m_pressure_req * 100 + 10;
    uint8_t b1 = throttle_req & 0xff;
    uint8_t b2 = (throttle_req & 0x1000) >> 8;
    
    apollo::drivers::canbus::Byte byte3(data + 3);
    apollo::drivers::canbus::Byte byte4(data + 4);
    byte3.set_value(b1, 0, 8);
    byte4.set_value(b2, 0, 2);


    //ACU3_BrakingControlFlag  bit:40  len:2
    b1 = m_brake_ctrl_sts & 0x03;
    apollo::drivers::canbus::Byte byte5(data + 5);
    byte5.set_value(b1, 0, 2);



    //ACU3_GearTarget   bit: 48	    len:3
    b1 = m_gear_req & 0x07;
    apollo::drivers::canbus::Byte byte6(data + 6);
    byte6.set_value(b1, 0, 3);


    //ACU3_GearControlFlag       bit: 51	    len:1
    b2 = m_gear_ctrl_st & 0x01;
    byte6.set_value(b2, 3, 1);


    //ACU3_LiveCounter bit: 60	len:4
    apollo::drivers::canbus::Byte byte7(data + 7);
    b1 = m_live_count & 0x0f;
    byte7.set_value(b1, 4, 4);


    //ACU3_Checksum  bit: 0   len:8
    uint8_t check_sum = 0;
    for (int i = 1; i < CAN_DATA_LENGTH; i++)
    {
        check_sum ^= data[i];
    }
    apollo::drivers::canbus::Byte byte0(data + 0);
    byte0.set_value(check_sum, 0, 8);
}

void Command_ACU3_0153::Reset()
{
    m_pressure_req = 0;
    m_brake_ctrl_sts = BrakeCtrlState::brake_control_state_No_Request;
    m_gear_ctrl_st = GearCtrlState::gear_control_state_No_Request;
    m_gear_req = GearRequest::gearing_request_P;
    m_epb_req = EPB_Request::epb_request_No_Request;
    m_live_count = 0;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers