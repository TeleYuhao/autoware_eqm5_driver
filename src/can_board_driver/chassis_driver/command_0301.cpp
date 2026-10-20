#include "command_0301.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{

Command_ACU1_0301::Command_ACU1_0301()
{
    Reset();
}

Command_ACU1_0301* Command_ACU1_0301::drive_throttle_request(double throttle)
{
    if (throttle > 100.0)
    {
        throttle = 100.0;
    }
    else if (throttle < 0.0)
    {
        throttle = 0.0;
    }
    m_req_throttle = throttle;
    return this;
}

Command_ACU1_0301* Command_ACU1_0301::drive_torque_request(int torque)
{
    if (torque > 1000)
    {
        torque = 1000;
    }
    else if (torque < 0)
    {
        torque = 0;
    }
    
    m_req_torque = torque;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::brake_deceleration_request(double dec)
{
    if (dec < -10.0)
    {
        dec = -10.0;
    }
    if (dec > 0.0)
    {
        dec = 0.0;
    }
    
    
    m_req_deceleration = dec;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::drive_speed_request(double req_speed)
{
    if (req_speed > 6.3)
    {
        req_speed = 6.3;
    }
    else if (req_speed < 0.0)
    {
        req_speed = 0.0;
    }
    m_req_speed = req_speed;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::drive_control_state(DriveCtlState drv_sts)
{
    m_drive_ctrl_sts = drv_sts;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::brake_control_state(BrakeCtrlState brake_sts)
{
    m_brake_ctrl_sts = brake_sts;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::gear_control_state(GearCtrlState gear_sts)
{
    m_gear_ctrl_sts = gear_sts;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::gear_request(GearRequest gear_req)
{
    m_gear_req = gear_req;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::epb_request(EPB_Request epb_req)
{
    m_epb_req = epb_req;
    return this;
}
Command_ACU1_0301* Command_ACU1_0301::live_counter(int count)
{
    m_live_count = count;
    return this;
}


void Command_ACU1_0301::UpdateData(uint8_t* data)
{
    memset(data, 0, CAN_DATA_LENGTH);

    //ACU1_DrivingThrottleRequest start bit:8 len:10, factor 0.1, 0~100%
    uint32_t throttle = m_req_throttle * 10;
    uint8_t b1 = throttle & 0xff;
    uint8_t b2 = (throttle >> 8) & 0x03;

    apollo::drivers::canbus::Byte byte1(data + 1);
    apollo::drivers::canbus::Byte byte2(data + 2);
    byte1.set_value(b1, 0, 8);
    byte2.set_value(b2, 0, 2);

    //ACU1_BrakingPressureRequest start bit:38 len:10, factor 0.01, 0~10MPa
    //（2026-03 版协议：原 bit18 Torque / bit28 Deceleration / bit40 Speed 字段已移除，
    //  压力请求编码到 bit38-47；bit18-37 保持 0）
    uint32_t req_brake_pressure = m_req_deceleration / -0.01;
    b1 = req_brake_pressure & 0x03;
    b2 = (req_brake_pressure >> 2) & 0xff;
    apollo::drivers::canbus::Byte byte4(data + 4);
    apollo::drivers::canbus::Byte byte5(data + 5);
    byte4.set_value(b1, 6, 2);
    byte5.set_value(b2, 0, 8);

    //ACU1_DrivingControlState  start bit:48	len:2
    uint32_t drv_ctrl_sts = m_drive_ctrl_sts;
    b1 = drv_ctrl_sts & 0x03;
    apollo::drivers::canbus::Byte byte6(data + 6);
    byte6.set_value(b1, 0, 2);

    //ACU1_BrakingControlState  start bit:50	len:2
    uint32_t brk_ctrl_sts = m_brake_ctrl_sts;
    b1 = brk_ctrl_sts & 0x03;
    byte6.set_value(b1, 2, 2);
    //ACU1_GearingControlState start bit:52	len:1
    uint32_t gear_ctrl_sts = m_gear_ctrl_sts;
    b1 = gear_ctrl_sts & 0x01;
    byte6.set_value(b1, 4, 1);
    //ACU1_GearingRequest  start bit:53	len:3
    uint32_t gear_req = m_gear_req;
    b1 = gear_req & 0x07;
    byte6.set_value(b1, 5, 3);

    //ACU1_EPBRequest start bit:56	len:2
    apollo::drivers::canbus::Byte byte7(data + 7);
    uint32_t epb_req = m_epb_req;
    b1 = epb_req & 0x03;
    byte7.set_value(b1, 0, 2);
    //ACU1_LiveCounter start bit:60	len:4
    uint32_t live_count = m_live_count;
    b1 = live_count & 0x0f;
    byte7.set_value(b1, 4, 4);

    //ACU1_Checksum 0 8
    uint8_t check_sum = 0;
    for (int i = 1; i < CAN_DATA_LENGTH; i++)
    {
        check_sum ^= data[i];
    }
    apollo::drivers::canbus::Byte byte0(data + 0);
    byte0.set_value(check_sum, 0, 8);
}

void Command_ACU1_0301::Reset()
{
    m_req_throttle = 0;
    m_req_torque = 0;
    m_req_deceleration = 0;
    m_req_speed = 0;
    m_drive_ctrl_sts = DriveCtlState::drive_control_state_No_Request;
    m_brake_ctrl_sts = BrakeCtrlState::brake_control_state_No_Request;
    m_gear_ctrl_sts = GearCtrlState::gear_control_state_No_Request;
    m_gear_req = GearRequest::gearing_request_P;
    m_epb_req = EPB_Request::epb_request_No_Request;
    m_live_count = 0;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers