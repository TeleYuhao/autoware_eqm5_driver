#ifndef __CAN_PARSE_03A5_H__
#define __CAN_PARSE_03A5_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ABS3_03A5: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3A5};

    typedef enum __wheel_speed_direction{
        __wheel_speed_direction_Stop = 0,
        __wheel_speed_direction_Forward,
        __wheel_speed_direction_Backward,
        __wheel_speed_direction_Invalid_Value
    }WheelSpeedDirection;

public:    
    // ABS3_Checksum	 	        start bit: 0	len:8	factor:1	offset:0	min:0 	 max:255	unit:check
    // ABS3_WheelPulse_FL		    start bit: 8	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
    int wheel_pulse_fl(const uint8_t* const data, int len);
    // ABS3_WheelPulse_FR		    start bit: 16	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
    int wheel_pulse_fr(const uint8_t* const data, int len);
    // ABS3_WheelPulse_RL		    start bit: 24	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
    int wheel_pulse_rl(const uint8_t* const data, int len);
    // ABS3_WheelPulse_RR		    start bit: 32	len:8	factor:1	offset:0	min:0 	 max:254	unit:pulse
    int wheel_pulse_rr(const uint8_t* const data, int len);
    // ABS3_WheelSpeedDirection_FL	start bit: 40	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
    WheelSpeedDirection wheel_speed_direction_fl(const uint8_t* const data, int len);
    // ABS3_WheelSpeedDirection_FR	start bit: 42	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
    WheelSpeedDirection wheel_speed_direction_fr(const uint8_t* const data, int len);
    // ABS3_WheelSpeedDirection_RL	start bit: 44	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
    WheelSpeedDirection wheel_speed_direction_rl(const uint8_t* const data, int len);
    // ABS3_WheelSpeedDirection_RR	start bit: 46	len:2	factor:1	offset:0	min:0 	 max:3	    unit:
    WheelSpeedDirection wheel_speed_direction_rr(const uint8_t* const data, int len);
    // ABS3_BrakeTorqueOnWheels		start bit: 48	len:12	factor:2	offset:0	min:0 	 max:8188	unit:Nm
    int brake_torque_on_wheel(const uint8_t* const data, int len);
    // ABS3_LiveCounter	       	    start bit: 60	len:4	factor:1	offset:0	min:0 	 max:15	    unit:count
    int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif