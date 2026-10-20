#include "command_0303.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{
Command_ACU3_0303::Command_ACU3_0303()
{
    Reset();
}
void Command_ACU3_0303::UpdateData(uint8_t* data)
{
     memset(data, 0, CAN_DATA_LENGTH);
    // ACU3_SteeringLampRequest
    uint8_t b1 = m_steering_lamp_req & 0x03;
    apollo::drivers::canbus::Byte byte1(data + 1);
    byte1.set_value(b1, 0, 2); 
    // ACU3_BeamLampRequest
    b1 = m_beam_lamp_req & 0x03;
    byte1.set_value(b1, 2, 2);
    // ponytail: 协议 ACU3 未定义 bit12双闪/bit13喇叭/bit18后雨刮，保留位一律不写。
    // 厂商确认 bit12 含义后再加回——底盘若校验保留位须为0，会丢整帧导致灯光全失效。
    // ACU3_FrontWiperRequest
    b1 = m_front_wiper_req & 0x03;
    apollo::drivers::canbus::Byte byte2(data + 2);
    byte2.set_value(b1, 0, 2);
    // ACU3_LiveCounter
    b1 = m_counter & 0x0f;
    apollo::drivers::canbus::Byte byte7(data + 7);
    byte7.set_value(b1, 4, 4);
    // ACU3_Checksum
    uint8_t check_sum = 0;
    for (int i = 1; i < CAN_DATA_LENGTH; i++)
    {
        check_sum ^= data[i];
    }
    apollo::drivers::canbus::Byte byte0(data + 0);
    byte0.set_value(check_sum, 0, 8);
}
void Command_ACU3_0303::Reset()
{
    m_steering_lamp_req = SteerLampRequest::__steering_lamp_request_Off;
    m_beam_lamp_req = BeamLampRequest::__beam_lamp_request_Off;
    m_front_wiper_req = WiperRequest::__wiper_request_Off;
    m_counter = 0;
}

// ACU3_SteeringLampRequest	   start bit:8	 len:2	factor:1	offset:0	min:0	 max:3	
Command_ACU3_0303* Command_ACU3_0303::steering_lamp_request(SteerLampRequest req)
{
    m_steering_lamp_req = req;
    return this;
}
// ACU3_BeamLampRequest	       start bit:10	 len:2	factor:1	offset:0	min:0	 max:3
Command_ACU3_0303* Command_ACU3_0303::beam_lamp_request(BeamLampRequest req)
{
    m_beam_lamp_req = req;
    return this;
}	
// ACU3_FrontWiperRequest	   start bit:16	 len:2	factor:1	offset:0	min:0	 max:3
Command_ACU3_0303* Command_ACU3_0303::front_wiper_request(WiperRequest req)
{
    m_front_wiper_req = req;
    return this;
}	
// ACU3_LiveCounter	           start bit:60	 len:4	factor:1	offset:0	min:0	 max:15	    count
Command_ACU3_0303* Command_ACU3_0303::live_counter(int cnt)
{
    m_counter = cnt;
    return this;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers