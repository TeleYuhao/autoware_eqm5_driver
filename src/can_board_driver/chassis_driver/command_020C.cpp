#include "command_020C.h"

namespace drivers{
namespace canbus{
namespace chassis{

uint8_t Command_ACS1_020C::braking_auto_control_status(const uint8_t* const data, const int len)
{
    uint8_t value = data[3] & 0x03;
    if (value > 1)
        return 0;
    return value;
}

uint8_t Command_ACS1_020C::braking_failure_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[5] & 0x30;
    uint8_t value = b1 >> 4;
    return value;
}

uint8_t Command_ACS1_020C::braking_takeover_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[3] & 0x0c;
    uint8_t value = b1 >> 2;
    if (value > 2)
        return 0;
    if (value == 1 || value == 2)
        return 1;
    return value;
}

uint8_t Command_ACS1_020C::driving_auto_control_status(const uint8_t* const data, const int len)
{
    uint8_t value = data[2] & 0x03;
    if (value > 1)
        return 0;
    return value;
}

uint8_t Command_ACS1_020C::driving_failure_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[5] & 0x0c;
    uint8_t value = b1 >> 2;
    return value;
}

uint8_t Command_ACS1_020C::driving_takeover_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[2] & 0x0c;
    uint8_t value = b1 >> 2;
    if (value > 2)
        return 0;
    if (value == 1 || value == 2)
        return 1;
    return value;
}

uint8_t Command_ACS1_020C::steering_auto_control_status(const uint8_t* const data, const int len)
{
    uint8_t value = data[1] & 0x03;
    if (value > 1)
        return 0;
    return value;
}

uint8_t Command_ACS1_020C::steering_failure_status(const uint8_t* const data, const int len)
{
    uint8_t value = data[5] & 0x03;
    return value;
}

uint8_t Command_ACS1_020C::steering_takeover_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[2] & 0x0c;
    uint8_t value = b1 >> 2;
    if (value > 2)
        return 0;
    if (value == 1 || value == 2)
        return 1;
    return value;
}

uint8_t Command_ACS1_020C::gear_auto_control_status(const uint8_t* const data, const int len)
{
    uint8_t value = data[4] & 0x03;
    if (value > 1)
        return 0;
    return value;
}

uint8_t Command_ACS1_020C::gear_failure_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[5] & 0xc0;
    uint8_t value = b1 >> 6;
    return value;
}

uint8_t Command_ACS1_020C::gear_takeover_status(const uint8_t* const data, const int len)
{
    uint8_t b1 = data[4] & 0x0c;
    uint8_t value = b1 >> 2;
        if (value > 2)
        return 0;
    if (value == 1 || value == 2)
        return 1;
    return value;
}

}
}
}
