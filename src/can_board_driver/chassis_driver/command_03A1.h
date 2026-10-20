#ifndef __CAN_PARSE_03A1_H__
#define __CAN_PARSE_03A1_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{

class Command_VCU1_03A1: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3A1};
    
    //VCU1_SteeringAngle 
    //start bit:8	len:14	factor:0.1	offset:-600	min:-600	max:600	unit:deg
    double steer_angle(const uint8_t* const data, int len);
    
    //VCU1_SteeringSpeed 
    //start bit:24	len:14	factor:0.1	offset:-600	min:-600	max:600	unit:deg/s
    double steer_speed(const uint8_t* const data, int len);


    //VCU1_ActualGear
    //start bit:40	len:4	factor:1	offset:0	min:0	max:15
    int actual_gear(const uint8_t* const data, int len);

    //VCU1_LeverInfo
    //start bit:44	len:4	factor:1	offset:0	min:0	max:15
    int lever_info(const uint8_t* const data, int len);
    
    //VCU1_GearLeverPosition
    //start bit:48	len:3	factor:1	offset:0	min:0	max:7
    int gear_lever_position(const uint8_t* const data, int len);
    
    //VCU1_GearParkButton
    //start bit:51	len:1	factor:1	offset:0	min:0	max:1
    int gear_park_button(const uint8_t* const data, int len);
    
    //VCU1_GearSecurityButton	
    //start bit:52	len:1	factor:1	offset:0	min:0	max:1
    int gear_security_button(const uint8_t* const data, int len);

    //VCU1_EPBSwitch
    //start bit:56	len:2	factor:1	offset:0	min:0	max:3
    int epb_switch(const uint8_t* const data, int len);

    //VCU1_EPBStatus（协议文档未记载；2026-10-16 实车实测为 EPB 状态）
    //start bit:58	len:2	factor:1	offset:0	min:0	max:3   0=释放 1=执行中 2=锁止
    int epb_status(const uint8_t* const data, int len);

    //VCU1_LiveCounter
    //start bit:60	len:4	factor:1	offset:0	min:0	max:15
    int live_counter(const uint8_t* const data, int len);

};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif