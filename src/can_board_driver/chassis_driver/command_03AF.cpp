#include "command_03AF.h"
namespace drivers{
namespace canbus{
namespace chassis{
// ADD1_ButtonJerk    start bit:8   len:1   factor:1     offset:0   min:0   max:1       unit:
Command_ADD1_03AF::BtnState Command_ADD1_03AF::button_jerk(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0x01;
    return static_cast<BtnState>(b1);
}
// ADD1_Button1       start bit:9   len:1   factor:1     offset:0   min:0   max:1       unit:
Command_ADD1_03AF::BtnState Command_ADD1_03AF::button_1(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x02) >> 1;
    return static_cast<BtnState>(b1);
}
// ADD1_Button2       start bit:10  len:1   factor:1     offset:0   min:0   max:1       unit:
Command_ADD1_03AF::BtnState Command_ADD1_03AF::button_2(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x04) >> 2;
    return static_cast<BtnState>(b1);
}
// ADD1_Button3       start bit:11  len:1   factor:1     offset:0   min:0   max:1       unit:
Command_ADD1_03AF::BtnState Command_ADD1_03AF::button_3(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x08) >> 3;
    return static_cast<BtnState>(b1);
}
// ADD1_VersionCode   start bit:32  len:8   factor:1     offset:0   min:0   max:255     unit:version
int Command_ADD1_03AF::version_code(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0xff);
    return b1;
}
// ADD1_VersionNumber start bit:40  len:16  factor:0.01  offset:0   min:0   max:655.35  unit:version
double Command_ADD1_03AF::vesion_num(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0xff);
    uint32_t b2 = (data[6] & 0xff) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01;
    return res;
}
// ADD1_LiveCounter   start bit:60  len:4   factor:1     offset:0   min:0   max:15      unit:count
int Command_ADD1_03AF::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers