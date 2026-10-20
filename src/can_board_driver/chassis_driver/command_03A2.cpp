#include "command_03A2.h"
namespace drivers{
namespace canbus{
namespace chassis{
double Command_VCU2_03A2::master_cylinder_pressure(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1];
    uint32_t b2 = data[2] & 0x07;
    uint32_t val = b2 << 8 | b1;
    double res = val * 0.1;
    return res;
}   

int Command_VCU2_03A2::cdds_status(const uint8_t* const data, int len)
{
    uint32_t b1 = data[2] & 0x08;
    uint32_t val = b1 >> 3;
    return val;
}
    
int Command_VCU2_03A2::brake_pedal_status(const uint8_t* const data, int len)
{
    uint32_t b1 = data[2] & 0x30;
    uint32_t val = b1 >> 4;
    return val;
}
    
int Command_VCU2_03A2::throttle_voltage(const uint8_t* const data, int len)
{
    uint32_t b1 = data[2] & 0xc0;
    uint32_t b2 = data[3];
    uint32_t val = b2 << 2 | b1 >> 6;
    int res = val * 2;
    return res;
}

double Command_VCU2_03A2::acc_pedal_position(const uint8_t* const data, int len)
{
    uint32_t b1 = data[4];
    double val = b1 * 0.4;
    return val;
}
    
double Command_VCU2_03A2::cal_acceleration_pedal_position(const uint8_t* const data, int len)
{
    uint32_t b1 = data[5];
    double val = b1 * 0.4;
    return val;
}    

double Command_VCU2_03A2::driver_torque(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6];
    uint32_t b2 = data[7] & 0x0f;
    uint32_t val = b2 << 8 | b1;
    double res = val * 0.25;
    return res;
}

//VCU2_LiveCounter	
//start bit:60	len:4	factor:1	 offset:0	min:0	max:15	    unit:count
int Command_VCU2_03A2::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = data[7] & 0xf0;
    uint32_t val = b1 >> 4;
    return val;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers