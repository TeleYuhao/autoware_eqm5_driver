#include "command_03B0.h"
namespace drivers{
namespace canbus{
namespace chassis{
// ENV1_TimeYear        start bit:8   len:6   factor:1   offset:2000    min:2000    max:2063    Year
int Command_ENV1_03B0::time_year(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0x3f;
    int32_t val = b1 + 2000;
    return val;
}
// ENV1_TimeMonth       start bit:14  len:4   factor:1   offset:1       min:1       max:12      Month
int Command_ENV1_03B0::time_month(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0xc0) >> 6;
    uint32_t b2 = (data[2] & 0x03);
    uint32_t val = b2 << 2 | b1;
    return val + 1;

}
// ENV1_TimeDay         start bit:18  len:5   factor:1   offset:1       min:1       max:31      Day
int Command_ENV1_03B0::time_day(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x7c) >> 2;
    return b1 + 1;
}
// ENV1_TimeHour        start bit:23  len:5   factor:1   offset:0       min:0       max:23      Hour
int Command_ENV1_03B0::time_hour(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x80) >> 7;
    uint32_t b2 = (data[3] & 0x0f);
    uint32_t val = b2 << 1 | b1;
    return val;
}
// ENV1_TimeMinute      start bit:28  len:6   factor:1   offset:0       min:0       max:59      Minute
int Command_ENV1_03B0::time_minute(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0xf0) >> 4;
    uint32_t b2 = (data[4] & 0x03);
    uint32_t val = b2 << 4 | b1;
    return val;
}
// ENV1_TimeSecond      start bit:34  len:6   factor:1   offset:0       min:0       max:59      Second
int Command_ENV1_03B0::time_second(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0xfc) >> 2;
    return b1;
}
// ENV1_BrightnessH     start bit:40  len:10  factor:6   offset:0       min:0       max:6138    LUX
int Command_ENV1_03B0::brightness_h(const uint8_t* const data, int len)
{
    uint32_t b1 = data[5] & 0xff;
    uint32_t b2 = data[6] & 0x03;
    uint32_t val = b2 << 8 | b1;
    return val * 6;
}
// ENV1_RainIntensity   start bit:56  len:4   factor:10  offset:0       min:0       max:150     %
int Command_ENV1_03B0::rain_intensity(const uint8_t* const data, int len)
{
    uint32_t b1 = data[7] & 0x0f;
    uint32_t val = b1 * 10;
    return val;
}
// ENV1_LiveCounter     start bit:60  len:4   factor:1   offset:0       min:0       max:15      count
int Command_ENV1_03B0::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers