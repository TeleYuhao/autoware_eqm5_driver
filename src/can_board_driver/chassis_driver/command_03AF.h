#ifndef __CAN_PARSE_03AF_H__
#define __CAN_PARSE_03AF_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ADD1_03AF: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3AF};
    
    typedef enum _button_sts{
        _button_sts_No_Press,
        _button_sts_Press
    }BtnState;
public:
// ADD1_Checksum      start bit:0   len:8   factor:1     offset:0   min:0   max:255     unit:check
// ADD1_ButtonJerk    start bit:8   len:1   factor:1     offset:0   min:0   max:1       unit:
BtnState button_jerk(const uint8_t* const data, int len);
// ADD1_Button1       start bit:9   len:1   factor:1     offset:0   min:0   max:1       unit:
BtnState button_1(const uint8_t* const data, int len);
// ADD1_Button2       start bit:10  len:1   factor:1     offset:0   min:0   max:1       unit:
BtnState button_2(const uint8_t* const data, int len);
// ADD1_Button3       start bit:11  len:1   factor:1     offset:0   min:0   max:1       unit:
BtnState button_3(const uint8_t* const data, int len);
// ADD1_VersionCode   start bit:32  len:8   factor:1     offset:0   min:0   max:255     unit:version
int version_code(const uint8_t* const data, int len);
// ADD1_VersionNumber start bit:40  len:16  factor:0.01  offset:0   min:0   max:655.35  unit:version
double vesion_num(const uint8_t* const data, int len);
// ADD1_LiveCounter   start bit:60  len:4   factor:1     offset:0   min:0   max:15      unit:count
int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif