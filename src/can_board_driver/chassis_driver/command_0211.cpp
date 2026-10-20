#include "command_0211.h"

namespace drivers{
namespace canbus{
namespace chassis{

float Command_VCU2_0211::accel_pedal_position(const uint8_t* const data, const int len)
{
    uint8_t val = data[1];
    return val * 0.4f;
}

float Command_VCU2_0211::vehicle_speed(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[3];
    uint8_t b2 = data[4] & 0x7f;
    float val = (b2 << 8 | b1) * 0.01f / 3.6f;
    return val;
}

uint8_t Command_VCU2_0211::break_pedal_status(const uint8_t* const data, const int len)
{
    uint8_t value = (data[6] & 0x30) >> 4;
    return value;
}

float Command_VCU2_0211::master_cylinder_pressure(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[5];
    uint8_t b2 = data[6] & 0x07;
    float val = (b2 << 8 | b1) * 0.1f;
    return val;
};

}//namespace chassis
} //namespace canbus
} //namespace drivers