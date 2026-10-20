#ifndef __CAN_PARSE_0302_H__
#define __CAN_PARSE_0302_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{

class Command_ACU2_0302: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x302};
    Command_ACU2_0302();
    void UpdateData(uint8_t* data);
    void Reset();
public:
    typedef enum _steering_control_state
    {
        _steering_control_state_No_Request = 0,
        _steering_control_state_Request,
        _steering_control_state_Reserved1,
        _steering_control_state_Reserved2

    }SteerCtrlState;
public:
    //ACU2_SteeringAngleRequest	   start bit:8   len:14	factor:0.1	offset:-600	min:-600    max:600	  unit:deg
    Command_ACU2_0302* steering_angle_request(double req_steer_angle);
    //ACU2_SteeringSpeedRequest	   start bit:24  len:9	factor:1	offset:0	min:0	    max:500	  unit:deg/s
    Command_ACU2_0302* steering_speed_request(int req_steer_speed);
    //ACU2_SteeringControlState	   start bit:56  len:2	factor:1	offset:0	min:0	    max:3	  unit:
    Command_ACU2_0302* steering_control_state(SteerCtrlState req_ctrl_sts);
    //ACU2_LiveCounter	           start bit:60  len:4	factor:1	offset:0	min:0	    max:15	  unit:count
    Command_ACU2_0302* live_counter(int cnt);
private:
    double m_req_steer_angle;
    int m_req_steer_speed;
    SteerCtrlState m_steer_ctrl_state;
    int m_counter;

};
}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif