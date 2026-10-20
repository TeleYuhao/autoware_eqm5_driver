#ifndef __CAN_PARSE_0154_H__
#define __CAN_PARSE_0154_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ACU4_0154: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x154};
    Command_ACU4_0154();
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
        __beam_lamp_request_Low_Beam,
        __beam_lamp_request_High_Beam
    }BeamLampRequest;

    typedef enum __hazard_lamp_request{
        __hazard_lamp_request_Off = 0,
        __hazard_lamp_request_On
    }HazardLampRequest;

public:

     //factor:1	 offset:0	min:0	    max:3	 unit: 
    Command_ACU4_0154* steering_lamp_request(SteerLampRequest req);

     //factor:1	 offset:0	min:0	    max:3	 unit: 
    Command_ACU4_0154* beam_lamp_request(BeamLampRequest req);	

    //factor:1	 offset:0	min:0	    max:1	 unit: 
    Command_ACU4_0154* hazard_lamp_request(HazardLampRequest req);


    Command_ACU4_0154* live_counter(int count);

private:

    SteerLampRequest m_steering_lamp_req;
    BeamLampRequest  m_beam_lamp_req;
    HazardLampRequest m_hazard_lamp_req;
    int m_live_count;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif