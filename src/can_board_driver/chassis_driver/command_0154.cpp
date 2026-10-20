#include "command_0154.h"
#include <string.h>
#include "byte.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{

Command_ACU4_0154::Command_ACU4_0154()
{
    Reset();
}
Command_ACU4_0154* Command_ACU4_0154::steering_lamp_request(SteerLampRequest req)
{
    m_steering_lamp_req = req;
    return this;
}


Command_ACU4_0154* Command_ACU4_0154::beam_lamp_request(BeamLampRequest req)
{
    m_beam_lamp_req = req;
    return this;
}

Command_ACU4_0154* Command_ACU4_0154::hazard_lamp_request(HazardLampRequest req)
{
    m_hazard_lamp_req = req;
    return this;
}



Command_ACU4_0154* Command_ACU4_0154::live_counter(int count)
{
    m_live_count = count;
    return this;
}

// UpdateData  开始移位解析
void Command_ACU4_0154::UpdateData(uint8_t* data)
{
    
    memset(data, 0, CAN_DATA_LENGTH);

    uint8_t b1 = m_steering_lamp_req & 0x03;
    uint8_t b2 = m_beam_lamp_req & 0x03;
    
    apollo::drivers::canbus::Byte byte1(data + 1);
    //ACU4_SteeringLampRequest     bit: 8  2
    byte1.set_value(b1, 0, 2);

    //ACU4_BeamLampRequest   bit: 12  len:2
    byte1.set_value(b2, 12, 2);

    //ACU4_LiveCounter bit: 60	len:4
    apollo::drivers::canbus::Byte byte7(data + 7);
    b1 = m_live_count & 0x0f;
    byte7.set_value(b1, 4, 4);

    //ACU2_Checksum  bit: 0 len:8
    uint8_t check_sum = 0;
    for (int i = 1; i < CAN_DATA_LENGTH; i++)
    {
        check_sum ^= data[i];
    }
    apollo::drivers::canbus::Byte byte0(data + 0);
    byte0.set_value(check_sum, 0, 8);
}

void Command_ACU4_0154::Reset()
{
    m_steering_lamp_req = SteerLampRequest::__steering_lamp_request_Off;
    m_beam_lamp_req = BeamLampRequest::__beam_lamp_request_Off;
    m_live_count = 0;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers