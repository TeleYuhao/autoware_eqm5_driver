#include "command_03AB.h"
namespace drivers{
namespace canbus{
namespace chassis{
// EPS1_OverlayInputTorque	 start bit:8    len:11  facor:0.01    offset:-10     min:-10     max:10      unit:Nm
double Command_EPS1_03AB::overlay_input_torque(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0xff;
    uint32_t b2 = (data[2] & 0x07) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01 -10.0;
    return res;
}
// EPS1_APAErrorStatus	     start bit:22   len:1   facor:1       offset:0       min:0       max:1       unit:
Command_EPS1_03AB::APA_ERROR Command_EPS1_03AB::apa_error_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x40) >> 6;
    return static_cast<Command_EPS1_03AB::APA_ERROR>(b1);
}
// EPS1_APARequestFeedback   start bit:23   len:1   facor:1       offset:0       min:0       max:1       unit:
Command_EPS1_03AB::APA_STATE Command_EPS1_03AB::apa_request_feedback(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x80) >> 7;
    return static_cast<Command_EPS1_03AB::APA_STATE>(b1);
}
// EPS1_ElectricLoad	     start bit:24   len:8   facor:0.5     offset:0       min:0       max:120     unit:A
double Command_EPS1_03AB::electric_load(const uint8_t* const data, int len)
{
    uint32_t b1 = data[3] & 0xff;
    double res = b1 * 0.5;
    return res;
}
// EPS1_APAAbortFeedback     start bit:32   len:5   facor:1       offset:0       min:0       max:31      unit:
Command_EPS1_03AB::APA_EXCEPTION Command_EPS1_03AB::apa_abort_feedback(const uint8_t* const data, int len)
{
    uint32_t b1 = data[4] & 0x1f;
    return static_cast<Command_EPS1_03AB::APA_EXCEPTION>(b1);
}
// EPS1_LKAStatus            start bit:37   len:3   facor:1       offset:0       min:0       max:7       unit:
Command_EPS1_03AB::LKA_STATE Command_EPS1_03AB::lka_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0xe0) >> 5;
    return static_cast<Command_EPS1_03AB::LKA_STATE>(b1);
}
// EPS1_HandSteeringTorque   start bit:48   len:11  facor:0.01    offset:-10     min:-10     max:10      unit:Nm
double Command_EPS1_03AB::head_steering_torque(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6];
    uint32_t b2 = (data[7] & 0x07) << 8;
    uint32_t val = b2 | b1;
    double res = val * 0.01 - 10.0;
    return res;
}
// EPS1_LiveCounter	         start bit:60   len:4   facor:1       offset:0       min:0       max:15      unit:count
int Command_EPS1_03AB::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}
}//namespace chassis
} //namespace canbus
} //namespace drivers