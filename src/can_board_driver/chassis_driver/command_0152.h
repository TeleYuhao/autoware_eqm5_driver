#ifndef __CAN_PARSE_0152_H__
#define __CAN_PARSE_0152_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ACU2_0152: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x152};
    Command_ACU2_0152();
    void UpdateData(uint8_t* data);
    void Reset();

public:
    typedef enum _drive_control_state
    {
        drive_control_state_Control_NoReq = 0,
        drive_control_state_Control_Req_Throttle,
        drive_control_state_Control_Req_Speed,
        drive_control_state_Control_Req_Acc        
    }DriveCtlState;


public:
    //ACU2_DrivingTargetThrottle	   
    //factor:0.1	 offset:0	   min:0	    max:100	 unit:Nm
    Command_ACU2_0152* drive_Throttle_request(double throttle);

    Command_ACU2_0152* live_counter(int count);

    //factor:1	 offset:0	   min:0	    max:3	  unit:
    Command_ACU2_0152* drive_control_state(DriveCtlState flag);
 
private:

    double m_req_throttle;
    

    DriveCtlState m_drive_flag_ctl;
    int m_live_count;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif