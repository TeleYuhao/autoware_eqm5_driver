#include "command_03AE.h"
namespace drivers{
namespace canbus{
namespace chassis{
// GW1_FuelValue        start bit:8   len:8   factor:1   offset0   min:0   max:254       unit:L
int Command_GW1_03AE::fuel_value(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0xff;
    return b1;
}
// GW1_IgnitionOffTime  start bit:16  len:12  factor:1   offset0   min:0   max:4093      unit:minute
int Command_GW1_03AE::ignition_off_time(const uint8_t* const data, int len)
{
    uint32_t b1 = data[2] & 0xff;
    uint32_t b2 = (data[3] & 0x0f) << 8;
    uint32_t val = b2 | b1;
    return val;
}
// GW1_OdometerValue    start bit:32  len:25  factor:0.1 offset0   min:0   max:3355443   unit:km
double Command_GW1_03AE::odometer_value(const uint8_t* const data, int len)
{
    uint32_t b1 = data[4] & 0xff;
    uint32_t b2 = (data[5] & 0xff) << 8;
    uint32_t b3 = (data[6] & 0xff) << 16;
    uint32_t b4 = (data[7] & 0x01) << 24;
    uint32_t val = b4 | b3 | b2 | b1;
    double res = val * 0.1;
    return res;
}
// GW1_LiveCounter      start bit:60  len:4   factor:1   offset0   min:0   max:15        unit:count
int Command_GW1_03AE::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers