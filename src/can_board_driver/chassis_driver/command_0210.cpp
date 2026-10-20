#include "command_0210.h"

namespace drivers{
namespace canbus{
namespace chassis{

int16_t Command_VCU1_0210::steering_angle(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[1];
    uint8_t b2 = data[2] & 0x3f;
    int16_t val = ((b2 << 8) | b1) / 10 - 600;
    // CAN协议精度是 0.1 deg，范围是 -600.0到600.0, actuator协议精度是1deg，范围是-600到600
    // return (val - 6000) * 0.1f; 
    return val;
}

int16_t Command_VCU1_0210::steering_speed(const uint8_t* const data, const int len)
{
    uint8_t b1 = (data[2] & 0xc0) >> 6;
    uint8_t b2 = data[3];
    uint8_t b3 = data[4] & 0x0f;
    // CAN协议精度是 0.1 deg/s，范围是 -600.0到600.0, actuator协议精度是1deg/s，范围是-600到600
    uint16_t val = ((b3 << 10) | (b2 << 2) | b1 ) / 10 - 600;
    return val;
}

float Command_VCU1_0210::hand_steering_torque(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[4] & 0xf0;
    uint8_t b2 = data[5] & 0x7f;
    uint16_t val = (b2 << 4) | b1;
    return val * 0.01f - 10.0f;
}

} // namespace chassis
} // namespace canbus
} // namespace drivers
