#ifndef __CAN_PARSE_0153_H__
#define __CAN_PARSE_0153_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ACU3_0153: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x153};
    Command_ACU3_0153();
    void UpdateData(uint8_t* data);
    void Reset();

public:


    typedef enum _brake_control_state
    {
        brake_control_state_No_Request = 0,
        brake_control_state_Presure_Request,
        brake_control_state_Dec_Request,
        brake_control_state_Reserved
    }BrakeCtrlState;



    typedef enum _gear_control_state
    {
        gear_control_state_No_Request = 0,
        gear_control_state_Request

    }GearCtrlState;



    typedef enum _gearing_request
    {
        gearing_request_P = 0,
        gearing_request_R,
        gearing_request_N,
        gearing_request_D,
        gearing_request_Reserved1,
        gearing_request_Reserved2,
        gearing_request_Reserved3,
        gearing_request_Reserved4
    } GearRequest;

    typedef enum _epb_request
    {
        epb_request_No_Request = 0,
        epb_request_Release,
        epb_request_Lock,
        epb_request_Reserve
    }EPB_Request;




public:
      
    //factor:0.01	 offset:0	min:0	    max:10	 unit:Mpa
    Command_ACU3_0153* drive_brake_request(double brake);

    //factor:1	 offset:0	min:0	    max:3	 unit:
    Command_ACU3_0153* brake_control_state(BrakeCtrlState brake_sts);

    //factor:1	 offset:0	min:0	    max:1	 unit:
    Command_ACU3_0153* gear_control_state(GearCtrlState gear_sts);

    //factor:1	 offset:0	min:0	    max:7	 unit:
    Command_ACU3_0153* gear_request(GearRequest gear_req);

    //factor:1	 offset:0	min:0	    max:3	 unit:
    Command_ACU3_0153* epb_request(EPB_Request epb_req);

    Command_ACU3_0153* live_counter(int count);

private:

    double m_pressure_req;
    BrakeCtrlState m_brake_ctrl_sts;
    GearCtrlState m_gear_ctrl_st;
    GearRequest m_gear_req;
    EPB_Request m_epb_req;
    int m_live_count;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif