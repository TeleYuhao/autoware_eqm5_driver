#ifndef __CAN_PARSE_03AA_H__
#define __CAN_PARSE_03AA_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ESC1_03AA: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3AA};
public:
    // ESC1_Checksum	     start bit:0	len:8	 factor:1	    offset: 0 	  min:0      max:255	unit:check
    // ESC1_AccelerationX	 start bit:8	len:12	 factor:0.01    offset:-20	  min:-20    max:20	    unit:m/s2
    double acceleration_x(const uint8_t* const data, int len);
    // ESC1_AccelerationY	 start bit:20	len:12	 factor:0.01    offset:-20	  min:-20	 max:20	    unit:m/s2
    double acceleration_y(const uint8_t* const data, int len);
    // ESC1_YawRate		     start bit:32	len:12	 factor:0.05    offset:-100	  min:-100	 max:100	unit:deg/s
    double yaw_rate(const uint8_t* const data, int len);
    // ESC1_LiveCounter		 start bit:60	len:4	 factor:1	    offset: 0	  min:0	     max:15	    unit:count
    int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif