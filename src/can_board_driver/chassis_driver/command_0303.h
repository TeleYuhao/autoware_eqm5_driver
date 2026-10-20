#ifndef __CAN_PARSE_0303_H__
#define __CAN_PARSE_0303_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{

class Command_ACU3_0303: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x303};
    Command_ACU3_0303();
    void UpdateData(uint8_t* data);
    void Reset();
public:
    typedef enum __steering_lamp_request{
        __steering_lamp_request_Off = 0,
        __steering_lamp_request_Left_On,
        __steering_lamp_request_Right_On,
        __steering_lamp_request_Reserved
    }SteerLampRequest;

    typedef enum __beam_lamp_request{
        __beam_lamp_request_Off = 0,
        __beam_lamp_request_Position,
        __beam_lamp_request_Low_Beam,
        __beam_lamp_request_High_Beam
    }BeamLampRequest;

    typedef enum __wiper_request{
        __wiper_request_Off = 0,
        __wiper_request_Spray,
        __wiper_request_Low_Speed,
        __wiper_request_High_Speed

    }WiperRequest;
public:
    // ACU3_SteeringLampRequest	   start bit:8	 len:2	factor:1	offset:0	min:0	 max:3	
    Command_ACU3_0303* steering_lamp_request(SteerLampRequest req);
    // ACU3_BeamLampRequest	       start bit:10	 len:2	factor:1	offset:0	min:0	 max:3
    Command_ACU3_0303* beam_lamp_request(BeamLampRequest req);	
    // ACU3_FrontWiperRequest	   start bit:16	 len:2	factor:1	offset:0	min:0	 max:3
    Command_ACU3_0303* front_wiper_request(WiperRequest req);
    // ACU3_LiveCounter	           start bit:60	 len:4	factor:1	offset:0	min:0	 max:15	    count
    Command_ACU3_0303* live_counter(int cnt);
private:
    SteerLampRequest m_steering_lamp_req;
    BeamLampRequest  m_beam_lamp_req;
    WiperRequest m_front_wiper_req;
    int m_counter;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif