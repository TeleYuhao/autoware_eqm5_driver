#ifndef __CAN_PARSE_03AC_H__
#define __CAN_PARSE_03AC_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_CDS1_03AC: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3AC};
    typedef enum _can_state{
        _can_state_Active = 0,
        _can_state_Deactive
    }CAN_STATE;

    typedef enum _steering_auto_control_sts{
        _steering_auto_control_sts_Inactive = 0,
        _steering_auto_control_sts_Active,
        _steering_auto_control_sts_Reserved1,
        _steering_auto_control_sts_Reserved2
    }SteerCtrlState;

    typedef enum _driving_auto_control_sts{
        _driving_auto_control_sts_Inactive = 0,
        _driving_auto_control_sts_Throttle_Active,
        _driving_auto_control_sts_Torque_Active,
        _driving_auto_control_sts_Reserved
    }DriveCtrlState;

    typedef enum _braking_auto_control_sts{
        _braking_auto_control_sts_Inactive = 0,
        _braking_auto_control_sts_Active,
        _braking_auto_control_sts_Reserved1,
        _braking_auto_control_sts_Reserved2
    }BrakeCtrlState;

    typedef enum _gearing_auto_control_sts{
        _gearing_auto_control_sts_Inactive = 0,
        _gearing_auto_control_sts_Active,
        _gearing_auto_control_sts_Reserved1,
        _gearing_auto_control_sts_Reserved2
    }GearCtrlState; 

    typedef enum _steering_failure_sts{
        _steering_failure_sts_No_Fail = 0,
        _steering_failure_sts_EPS_Fail,
        _steering_failure_sts_SAS_Fail,
        _steering_failure_sts_APA_Fail
    }SteerErrState;

    typedef enum _driving_failure_sts{
        _driving_failure_sts_No_Fail = 0,
        _driving_failure_sts_HCU_Fail,
        _driving_failure_sts_Reserved1,
        _driving_failure_sts_Reserved2
    }DriveErrState;
    typedef enum _braking_failure_sts{
        _braking_failure_sts_No_Fail = 0,
        _braking_failure_sts_ESP_Fail,
        _braking_failure_sts_SS_Fail,
        _braking_failure_sts_HCU_Fail
    }BrakeErrState; 
    typedef enum _gearing_failure_sts{
        _gearing_failure_sts_No_Fail = 0,
        _gearing_failure_sts_EGSM_Fail,
        _gearing_failure_sts_HCU_Fail,
        _gearing_failure_sts_Reserved
    }GearErrState; 

    typedef enum _control_takeover_state{
        _control_takeover_state_Inactive = 0,
        _control_takeover_state_Temp_Active,
        _control_takeover_state_Active,
        _control_takeover_state_Reserved
    }CtrlTakeOverState;
public:
    // CDS1_Checksum        start bit:0    len:8   factor:1   offset:0   min:0   max:255     check

    // CDS1_ValidityCAN0    start bit:8    len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can0(const uint8_t* const data, int len);
    // CDS1_ValidityCAN1    start bit:9    len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can1(const uint8_t* const data, int len);
    // CDS1_ValidityCAN2    start bit:10   len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can2(const uint8_t* const data, int len);
    // CDS1_ValidityCAN3    start bit:11   len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can3(const uint8_t* const data, int len);
    // CDS1_ValidityCAN4    start bit:12   len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can4(const uint8_t* const data, int len);
    // CDS1_ValidityCAN5    start bit:13   len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can5(const uint8_t* const data, int len);
    // CDS1_ValidityCAN6    start bit:14   len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can6(const uint8_t* const data, int len);
    // CDS1_ValidityCAN7    start bit:15   len:1   factor:1   offset:0   min:0   max:1
    CAN_STATE validity_can7(const uint8_t* const data, int len);

    // CDS1_SteeringAutoControlSt   start bit:16   len:2   factor:1   offset:0   min:0   max:3
    SteerCtrlState steering_auto_control_sts(const uint8_t* const data, int len);
    // CDS1_DrivingAutoControlSt    start bit:18   len:2   factor:1   offset:0   min:0   max:3
    DriveCtrlState driving_auto_control_sts(const uint8_t* const data, int len);
    // CDS1_BrakingAutoControlSt    start bit:20   len:2   factor:1   offset:0   min:0   max:3
    BrakeCtrlState braking_auto_control_sts(const uint8_t* const data, int len);
    // CDS1_GearingAutoControlSt    start bit:22   len:2   factor:1   offset:0   min:0   max:3
    GearCtrlState gearing_auto_control_sts(const uint8_t* const data, int len);
    // CDS1_SteeringFailureSt       start bit:24   len:2   factor:1   offset:0   min:0   max:3
    SteerErrState steering_failure_sts(const uint8_t* const data, int len);
    // CDS1_DrivingFailureSt        start bit:26   len:2   factor:1   offset:0   min:0   max:3
    DriveErrState driving_failure_sts(const uint8_t* const data, int len);
    // CDS1_BrakingFailureSt        start bit:28   len:2   factor:1   offset:0   min:0   max:3
    BrakeErrState braking_failure_sts(const uint8_t* const data, int len);
    // CDS1_GearingFailureSt        start bit:30   len:2   factor:1   offset:0   min:0   max:3
    GearErrState gearing_failure_sts(const uint8_t* const data, int len);
    // CDS1_SteeringTakeOverSt      start bit:32   len:2   factor:1   offset:0   min:0   max:3
    CtrlTakeOverState steering_take_over_sts(const uint8_t* const data, int len);
    // CDS1_DrivingTakeOverSt       start bit:34   len:2   factor:1   offset:0   min:0   max:3
    CtrlTakeOverState driving_take_over_sts(const uint8_t* const data, int len);
    // CDS1_BrakingTakeOverSt       start bit:36   len:2   factor:1   offset:0   min:0   max:3
    CtrlTakeOverState braking_take_over_sts(const uint8_t* const data, int len);
    // CDS1_GearingTakeOverSt       start bit:38   len:2   factor:1   offset:0   min:0   max:3
    CtrlTakeOverState gearing_take_over_sts(const uint8_t* const data, int len);
    // CDS1_SteeringStateMachine    start bit:40   len:4   factor:1   offset:0   min:0   max:15  value
    int steering_state_machine(const uint8_t* const data, int len);
    // CDS1_DrivingStateMachine     start bit:44   len:4   factor:1   offset:0   min:0   max:15  value
    int driving_state_machine(const uint8_t* const data, int len);
    // CDS1_BrakingStateMachine     start bit:48   len:4   factor:1   offset:0   min:0   max:15  value
    int braking_state_machine(const uint8_t* const data, int len);
    // CDS1_GearingStateMachine     start bit:52   len:4   factor:1   offset:0   min:0   max:15  value
    int gearing_state_machine(const uint8_t* const data, int len);
    // CDS1_LiveCounter             start bit:60   len:4   factor:1   offset:0   min:0   max:15  count
    int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif