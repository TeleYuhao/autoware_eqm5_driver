#ifndef __CAN_PARSE_03A3_H__
#define __CAN_PARSE_03A3_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{

class Command_ABS1_03A3: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3A3};

    typedef enum __engine_sts{
        __engine_sts_Engine_Off = 0,
        __engine_sts_Cranking,
        __engine_sts_Running,
        __engine_sts_Reserved1,
        __engine_sts_Reserved2,
        __engine_sts_Reserved3,
        __engine_sts_Reserved4,
        __engine_sts_Invalid_Value
    }EngineState;

    typedef enum __stand_still_sts{
        __stand_still_sts_Inactive = 0,
        __stand_still_sts_Active
    }StandStillStatus;

    typedef enum __driving_direction{
        __driving_direction_Stop = 0,
        __driving_direction_Forward,
        __driving_direction_Backward,
        __driving_direction_Invalid_Value
    }DriveDirection;

public:
    // ABS1_EngineSpeed	       start bit:8	   len:16	factor:0.25	  offset:0	 min:0	 max:15000	unit:rpm
    double engine_speed(const uint8_t* const data, int len);
    // ABS1_EngineSt	       start bit:24	   len:3	factor:1	  offset:0	 min:0	 max:7	    unit:
    EngineState engine_sts(const uint8_t* const data, int len);
    // ABS1_StandStillStatus   start bit:27	   len:1	factor:1	  offset:0	 min:0	 max:1	    unit:
    StandStillStatus stand_still_sts(const uint8_t* const data, int len);
    // ABS1_VehicleSpeed	   start bit:32	   len:15	factor:0.01	  offset:0	 min:0	 max:300	unit:km/h
    double vehicle_speed(const uint8_t* const data, int len);
    // ABS1_DrivingDirection   start bit:48	   len:2	factor:1	  offset:0	 min:0	 max:3	    unit:
    DriveDirection driving_direction(const uint8_t* const data, int len);
    // ABS1_LiveCounter	Intel  start bit:60	   len:4	factor:1	  offset:0	 min:0	 max:15	    unit:count
    int live_counter(const uint8_t* const data, int len);
};



}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif