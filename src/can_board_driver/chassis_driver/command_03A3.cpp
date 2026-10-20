#include "command_03A3.h"
namespace drivers{
namespace canbus{
namespace chassis{

// ABS1_EngineSpeed	       start bit:8	   len:16	factor:0.25	  offset:0	 min:0	 max:15000	unit:rpm
double Command_ABS1_03A3::engine_speed(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1];
    uint32_t b2 = data[2] << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.25;
    return res;
}
// ABS1_EngineSt	       start bit:24	   len:3	factor:1	  offset:0	 min:0	 max:7	    unit:
Command_ABS1_03A3::EngineState Command_ABS1_03A3::engine_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = data[3] & 0x07;
    return static_cast<Command_ABS1_03A3::EngineState>(b1);
}
// ABS1_StandStillStatus   start bit:27	   len:1	factor:1	  offset:0	 min:0	 max:1	    unit:
Command_ABS1_03A3::StandStillStatus Command_ABS1_03A3::stand_still_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0x08) >> 3;
    return static_cast<Command_ABS1_03A3::StandStillStatus>(b1);
}
// ABS1_VehicleSpeed	   start bit:32	   len:15	factor:0.01	  offset:0	 min:0	 max:300	unit:km/h
double Command_ABS1_03A3::vehicle_speed(const uint8_t* const data, int len)
{
    uint32_t b1 = data[4];
    uint32_t b2 = (data[5] & 0x7f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01;
    return res;
}
// ABS1_DrivingDirection   start bit:48	   len:2	factor:1	  offset:0	 min:0	 max:3	    unit:
Command_ABS1_03A3::DriveDirection Command_ABS1_03A3::driving_direction(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6] & 0x03;
    return static_cast<Command_ABS1_03A3::DriveDirection>(b1);
}
// ABS1_LiveCounter	Intel  start bit:60	   len:4	factor:1	  offset:0	 min:0	 max:15	    unit:count
int Command_ABS1_03A3::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers