#ifndef __CAN_PARSE_03A4_H__
#define __CAN_PARSE_03A4_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ABS2_03A4: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3A4};
    int check_command(const uint8_t* const data, int len);
    // ABS2_WheelSpeed_FL	start bit:0	    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
    double wheel_speed_fl(const uint8_t* const data, int len);
    // ABS2_WheelSpeed_FR	start bit:16    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
    double wheel_speed_fr(const uint8_t* const data, int len);
    // ABS2_WheelSpeed_RL	start bit:32    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
    double wheel_speed_rl(const uint8_t* const data, int len);
    // ABS2_WheelSpeed_RR	start bit:48    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
    double wheel_speed_rr(const uint8_t* const data, int len);

};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif