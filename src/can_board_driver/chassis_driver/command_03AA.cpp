#include "command_03AA.h"
#include <iostream>
namespace drivers{
namespace canbus{
namespace chassis{
// ESC1_AccelerationX	 start bit:8	len:12	 factor:0.01    offset:-20	  min:-20    max:20	    unit:m/s2
double Command_ESC1_03AA::acceleration_x(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0xff;
    uint32_t b2 = (data[2] & 0x0f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01 -20.0;
    return res;
}
// ESC1_AccelerationY	 start bit:20	len:12	 factor:0.01    offset:-20	  min:-20	 max:20	    unit:m/s2
double Command_ESC1_03AA::acceleration_y(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0xf0) >> 4;
    uint32_t b2 = (data[3] & 0xff) << 4;
    uint32_t val = b2 | b1;
    double res = val * 0.01 -20.0;
    return res;
}
// ESC1_YawRate		     start bit:32	len:12	 factor:0.05    offset:-100	  min:-100	 max:100	unit:deg/s
double Command_ESC1_03AA::yaw_rate(const uint8_t* const data, int len)
{
    uint32_t b1 = data[4] & 0xff;
    uint32_t b2 = (data[5] & 0x0f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.05 -100.0;
    return res;
}
// ESC1_LiveCounter		 start bit:60	len:4	 factor:1	    offset: 0	  min:0	     max:15	    unit:count
int Command_ESC1_03AA::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers