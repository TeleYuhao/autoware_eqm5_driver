#ifndef __CAN_PARSE_0151_H__
#define __CAN_PARSE_0151_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ACU1_0151: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x151};
    Command_ACU1_0151();
    void UpdateData(uint8_t* data);
    void Reset();

public:
    typedef enum _steer_control_state
    {
        steer_control_state_Control_NoFlag = 0,
        steer_control_state_Control_Request,
        steer_control_state_Control_Reserved,
        steer_control_state_Control_Reserved1        
    }SteerCtlState;


public:
    //ACU1_ACU1_SteeringTargetAngle	   
    //factor:0.1	 offset:600	   min:-600	    max:600	 unit:deg
    Command_ACU1_0151* steering_angle_request(double angle);

    //ACU1_SteeringTargetSpeed	   
    //factor:1	 offset:0	min:0	    max:500      unit:	deg/s
    Command_ACU1_0151* steering_speed_request(int torque);

    //ACU1_SteeringControlFlag
    //factor:1 offset:0	min:0  max:3	 u
    Command_ACU1_0151* steering_control_state(SteerCtlState flag);
    

    Command_ACU1_0151* live_counter(int count);
private:

    double m_req_steer_angle;
    int m_req_steer_speed;

    SteerCtlState m_steer_flag_ctl;
    int m_live_count;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif