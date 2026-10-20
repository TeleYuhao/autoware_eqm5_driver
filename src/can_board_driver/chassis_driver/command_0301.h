#ifndef __CAN_PARSE_0301_H__
#define __CAN_PARSE_0301_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ACU1_0301: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x301};
    Command_ACU1_0301();
    void UpdateData(uint8_t* data);
    void Reset();

public:
    // 枚举值表以《eqm5-1 自动驾驶说明》ACU1 0x301 定义为准
    typedef enum _drive_control_state
    {
        drive_control_state_No_Request = 0,
        drive_control_state_Acceleration_Request,
        drive_control_state_Throttle_Request,
        drive_control_state_Reserved
    }DriveCtlState;

    typedef enum _brake_control_state
    {
        brake_control_state_No_Request = 0,
        brake_control_state_Deceleration_Request,
        brake_control_state_Pressure_Request,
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
    //ACU1_DrivingThrottleRequest	   
    //factor:0.1	 offset:0	min:0	    max:100	 unit:%
    Command_ACU1_0301* drive_throttle_request(double throttle);

    //ACU1_DrivingTorqueRequest	   	   
    //factor:1	 offset:0	min:0	    max:1000 unit:	Nm
    Command_ACU1_0301* drive_torque_request(int torque);

    //ACU1_BrakingPressureRequest (PDF 0x301 bit38 len10 factor0.01 max10MPa)
    //入参 dec 为负的请求压力值：dec=-P 表示请求 P MPa，内部按 P/0.01 编码到 bit38。
    //保留旧函数名（历史实现为减速度语义，2026-03 车机构建已改为压力语义）。
    Command_ACU1_0301* brake_deceleration_request(double dec);

    //ACU1_DrivingSpeedRequest：2026-03 协议已移除，UpdateData 不再编码，仅保留接口兼容。
    Command_ACU1_0301* drive_speed_request(double req_speed);

    //ACU1_DrivingControlState         
    //factor:1	 offset:0	min:0	    max:3	unit:
    Command_ACU1_0301* drive_control_state(DriveCtlState drv_sts);

    //ACU1_BrakingControlState	       
    //factor:1	 offset:0	min:0	    max:3	unit:
    Command_ACU1_0301* brake_control_state(BrakeCtrlState brake_sts);

    //ACU1_GearingControlState	       
    //factor:1	 offset:0	min:0	    max:1	unit:
    Command_ACU1_0301* gear_control_state(GearCtrlState gear_sts);

    //ACU1_GearingRequest	           
    //factor:1	 offset:0	min:0	    max:7	unit:
    Command_ACU1_0301* gear_request(GearRequest gear_req);
    //ACU1_EPBRequest	               
    //factor:1	 offset:0	min:0	    max:3	unit:
    Command_ACU1_0301* epb_request(EPB_Request epb_req);
    //ACU1_LiveCounter	               
    //factor:1	 offset:0	min:0	    max:15	 unit:count
    Command_ACU1_0301* live_counter(int count);
private:
    double m_req_throttle;
    int m_req_torque;
    double m_req_deceleration;
    double m_req_speed;
    DriveCtlState m_drive_ctrl_sts;
    BrakeCtrlState m_brake_ctrl_sts;
    GearCtrlState m_gear_ctrl_sts;
    GearRequest m_gear_req;
    EPB_Request m_epb_req;
    int m_live_count;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif