#ifndef __CAN_PARSE_03AE_H__
#define __CAN_PARSE_03AE_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_GW1_03AE: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3AE};
public:
// GW1_Checksum         start bit:0   len:8   factor:1   offset0   min:0   max:255       unit:check
// GW1_FuelValue        start bit:8   len:8   factor:1   offset0   min:0   max:254       unit:L
int fuel_value(const uint8_t* const data, int len);
// GW1_IgnitionOffTime  start bit:16  len:12  factor:1   offset0   min:0   max:4093      unit:minute
int ignition_off_time(const uint8_t* const data, int len);
// GW1_OdometerValue    start bit:32  len:25  factor:0.1 offset0   min:0   max:3355443   unit:km
double odometer_value(const uint8_t* const data, int len);
// GW1_LiveCounter      start bit:60  len:4   factor:1   offset0   min:0   max:15        unit:count
int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif