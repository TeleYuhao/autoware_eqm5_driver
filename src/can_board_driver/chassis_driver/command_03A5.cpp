#include "command_03A5.h"
namespace drivers{
namespace canbus{
namespace chassis{

// ABS3_WheelPulse_FL		    start bit: 8	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
int Command_ABS3_03A5::wheel_pulse_fl(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0xff;
    return b1;
}
// ABS3_WheelPulse_FR		    start bit: 16	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
int Command_ABS3_03A5::wheel_pulse_fr(const uint8_t* const data, int len)
{
    uint32_t b1 = data[2] & 0xff;
    return b1;
}
// ABS3_WheelPulse_RL		    start bit: 24	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
int Command_ABS3_03A5::wheel_pulse_rl(const uint8_t* const data, int len)
{
    uint32_t b1 = data[3] & 0xff;
    return b1;
}
// ABS3_WheelPulse_RR		    start bit: 32	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
int Command_ABS3_03A5::wheel_pulse_rr(const uint8_t* const data, int len)
{   
    uint32_t b1 = data[4] & 0xff;
    return b1;
}
// ABS3_WheelSpeedDirection_FL	start bit: 40	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
Command_ABS3_03A5::WheelSpeedDirection Command_ABS3_03A5::wheel_speed_direction_fl(const uint8_t* const data, int len)
{
    uint32_t b1 = data[5] & 0x03;
    return static_cast<Command_ABS3_03A5::WheelSpeedDirection>(b1);
}
// ABS3_WheelSpeedDirection_FR	start bit: 42	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
Command_ABS3_03A5::WheelSpeedDirection Command_ABS3_03A5::wheel_speed_direction_fr(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x0c0) >> 2;
    return static_cast<Command_ABS3_03A5::WheelSpeedDirection>(b1);
}
// ABS3_WheelSpeedDirection_RL	start bit: 44	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
Command_ABS3_03A5::WheelSpeedDirection Command_ABS3_03A5::wheel_speed_direction_rl(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x0300) >> 4;
    return static_cast<Command_ABS3_03A5::WheelSpeedDirection>(b1);
}
// ABS3_WheelSpeedDirection_RR	start bit: 46	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
Command_ABS3_03A5::WheelSpeedDirection Command_ABS3_03A5::wheel_speed_direction_rr(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0xc000) >> 6;
    return static_cast<Command_ABS3_03A5::WheelSpeedDirection>(b1);
}
// ABS3_BrakeTorqueOnWheels		start bit: 48	len:12	factor:2	offset:0	min:0 	 max:8188	unit:Nm
int Command_ABS3_03A5::brake_torque_on_wheel(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6] & 0xff;
    uint32_t b2 = (data[7] & 0x0f) << 8;
    uint32_t val = b2 | b1;
    int res = val * 2;
    return res;
}
// ABS3_LiveCounter	       	    start bit: 60	len:4	factor:1	offset:0	min:0 	 max:15	    unit:count
int Command_ABS3_03A5::live_counter(const uint8_t* const data, int len)
{
    uint32_t b2 = (data[7] & 0xf0) >> 4;
    return b2;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers