#include "command_03A4.h"
namespace drivers{
namespace canbus{
namespace chassis{

//no check sum byte
int check_command(const uint8_t* const data, int len)
{
    return 1;
}

// ABS2_WheelSpeed_FL	start bit:0	    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
double Command_ABS2_03A4::wheel_speed_fl(const uint8_t* const data, int len)
{
    uint32_t b1 = data[0];
    uint32_t b2 = (data[1] & 0x7f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01;
    return res;
}
// ABS2_WheelSpeed_FR	start bit:16    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
double Command_ABS2_03A4::wheel_speed_fr(const uint8_t* const data, int len)
{
    uint32_t b1 = data[2];
    uint32_t b2 = (data[3] & 0x7f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01;
    return res;
}
// ABS2_WheelSpeed_RL	start bit:32    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
double Command_ABS2_03A4::wheel_speed_rl(const uint8_t* const data, int len)
{
    uint32_t b1 = data[4];
    uint32_t b2 = (data[5] & 0x7f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01;
    return res;
}
// ABS2_WheelSpeed_RR	start bit:48    len:15	 factor:0.01	offset:0	min:0	max:300	 unit:km/h
double Command_ABS2_03A4::wheel_speed_rr(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6];
    uint32_t b2 = (data[7] & 0x7f) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01;
    return res;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers