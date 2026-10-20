#ifndef __CAN_PARSE_03B0_H__
#define __CAN_PARSE_03B0_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ENV1_03B0: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3B0};
public:
// ENV1_Checksum        start bit:0   len:8   factor:1   offset:0       min:0       max:255     check
// ENV1_TimeYear        start bit:8   len:6   factor:1   offset:2000    min:2000    max:2063    Year
int time_year(const uint8_t* const data, int len);
// ENV1_TimeMonth       start bit:14  len:4   factor:1   offset:1       min:1       max:12      Month
int time_month(const uint8_t* const data, int len);
// ENV1_TimeDay         start bit:18  len:5   factor:1   offset:1       min:1       max:31      Day
int time_day(const uint8_t* const data, int len);
// ENV1_TimeHour        start bit:23  len:5   factor:1   offset:0       min:0       max:23      Hour
int time_hour(const uint8_t* const data, int len);
// ENV1_TimeMinute      start bit:28  len:6   factor:1   offset:0       min:0       max:59      Minute
int time_minute(const uint8_t* const data, int len);
// ENV1_TimeSecond      start bit:34  len:6   factor:1   offset:0       min:0       max:59      Second
int time_second(const uint8_t* const data, int len);
// ENV1_BrightnessH     start bit:40  len:10  factor:6   offset:0       min:0       max:6138    LUX
int brightness_h(const uint8_t* const data, int len);
// ENV1_RainIntensity   start bit:56  len:4   factor:10  offset:0       min:0       max:150     %
int rain_intensity(const uint8_t* const data, int len);
// ENV1_LiveCounter     start bit:60  len:4   factor:1   offset:0       min:0       max:15      count
int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif