#include "command_03AC.h"
namespace drivers{
namespace canbus{
namespace chassis{

// CDS1_ValidityCAN0    start bit:8    len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can0(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0x01;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN1    start bit:9    len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can1(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x02) >> 1;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN2    start bit:10   len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can2(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x04) >> 2;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN3    start bit:11   len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can3(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x08) >> 3;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN4    start bit:12   len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can4(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x10) >> 4;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN5    start bit:13   len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can5(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x20) >> 5;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN6    start bit:14   len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can6(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x40) >> 6;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_ValidityCAN7    start bit:15   len:1   factor:1   offset:0   min:0   max:1
Command_CDS1_03AC::CAN_STATE Command_CDS1_03AC::validity_can7(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x80) >> 7;
    return static_cast<CAN_STATE>(b1);
}
// CDS1_SteeringAutoControlSt   start bit:16   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::SteerCtrlState Command_CDS1_03AC::steering_auto_control_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x03);
    return static_cast<SteerCtrlState>(b1);
}
// CDS1_DrivingAutoControlSt    start bit:18   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::DriveCtrlState Command_CDS1_03AC::driving_auto_control_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x0c) >> 2;
    return static_cast<DriveCtrlState>(b1);
}
// CDS1_BrakingAutoControlSt    start bit:20   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::BrakeCtrlState Command_CDS1_03AC::braking_auto_control_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x30) >> 4;
    return static_cast<BrakeCtrlState>(b1);
}
// CDS1_GearingAutoControlSt    start bit:22   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::GearCtrlState Command_CDS1_03AC::gearing_auto_control_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0xc0) >> 6;
    return static_cast<GearCtrlState>(b1);
}
// CDS1_SteeringFailureSt       start bit:24   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::SteerErrState Command_CDS1_03AC::steering_failure_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = data[3] & 0x03;
    return static_cast<SteerErrState>(b1);
}
// CDS1_DrivingFailureSt        start bit:26   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::DriveErrState Command_CDS1_03AC::driving_failure_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0x0c) >> 2;
    return static_cast<DriveErrState>(b1);
}
// CDS1_BrakingFailureSt        start bit:28   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::BrakeErrState Command_CDS1_03AC::braking_failure_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0x30) >> 4;
    return static_cast<BrakeErrState>(b1);
}
// CDS1_GearingFailureSt        start bit:30   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::GearErrState Command_CDS1_03AC::gearing_failure_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0xc0) >> 6;
    return static_cast<GearErrState>(b1);
}
// CDS1_SteeringTakeOverSt      start bit:32   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::CtrlTakeOverState Command_CDS1_03AC::steering_take_over_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0x03);
    return static_cast<CtrlTakeOverState>(b1);
}
// CDS1_DrivingTakeOverSt       start bit:34   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::CtrlTakeOverState Command_CDS1_03AC::driving_take_over_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0x0c) >> 2;
    return static_cast<CtrlTakeOverState>(b1);
}
// CDS1_BrakingTakeOverSt       start bit:36   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::CtrlTakeOverState Command_CDS1_03AC::braking_take_over_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0x30) >> 4;
    return static_cast<CtrlTakeOverState>(b1);
}
// CDS1_GearingTakeOverSt       start bit:38   len:2   factor:1   offset:0   min:0   max:3
Command_CDS1_03AC::CtrlTakeOverState Command_CDS1_03AC::gearing_take_over_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0xc0) >> 6;
    return static_cast<CtrlTakeOverState>(b1);
}
// CDS1_SteeringStateMachine    start bit:40   len:4   factor:1   offset:0   min:0   max:15  value
int Command_CDS1_03AC::steering_state_machine(const uint8_t* const data, int len)
{
    uint32_t b1 = data[5] & 0x0f;
    return b1;
}
// CDS1_DrivingStateMachine     start bit:44   len:4   factor:1   offset:0   min:0   max:15  value
int Command_CDS1_03AC::driving_state_machine(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0xf0) >> 4;
    return b1;
}
// CDS1_BrakingStateMachine     start bit:48   len:4   factor:1   offset:0   min:0   max:15  value
int Command_CDS1_03AC::braking_state_machine(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[6] & 0x0f);
    return b1;
}
// CDS1_GearingStateMachine     start bit:52   len:4   factor:1   offset:0   min:0   max:15  value
int Command_CDS1_03AC::gearing_state_machine(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[6] & 0xf0) >> 4;
    return b1;
}
// CDS1_LiveCounter             start bit:60   len:4   factor:1   offset:0   min:0   max:15  count
int Command_CDS1_03AC::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers