#include "command_0212.h"

namespace drivers{
namespace canbus{
namespace chassis{

uint8_t Command_VCU3_0212::lever_info(const uint8_t* const data, const int len)
{
    uint8_t val = data[1] & 0x0f;
    // actuator.msg中 1~4是PRND，0是无效, CAN中对应是0~3, 9~13是保留 14是连接失败 15是无效
    if (val == 15 || (val > 8 && val < 14))
    {
        val = 0; 
    }
    else{
        val += 1;
    }
    return val;
}

uint8_t Command_VCU3_0212::gear_lever_position(const uint8_t* const data, const int len)
{
    uint8_t val = data[2] & 0x07;
    return val;
}

uint8_t Command_VCU3_0212::gear_sucurity_button(const uint8_t* const data, const int len)
{
    uint8_t val = (data[2] & 0x20) >> 5;
    return val;
}

uint8_t Command_VCU3_0212::gear_park_button(const uint8_t* const data, const int len)
{
    uint8_t val = (data[2] & 0x10) >> 4;
    // actuator.msg中 1是无效, 2是驻车, CAN中对应是0~1
    val += 1;
    return val;
}

int Command_VCU3_0212::throttle_voltage(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[4];
    uint8_t b2 = data[5] & 0x07;
    int val = b2 << 8 | b1;
    return val;
}  

} // namespace chassis
} // namespace canbus
} // namespace drivers
