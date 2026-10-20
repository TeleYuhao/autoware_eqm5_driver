#ifndef __CAN_PARSE_03AB_H__
#define __CAN_PARSE_03AB_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_EPS1_03AB: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3AB};
    typedef enum __apa_error{
        __apa_error_No_Error = 0,
        __apa_error_Error
    }APA_ERROR;
    
    typedef enum __apa_state{
        __apa_state_Disable = 0,
        __apa_state_Enable
    }APA_STATE;

    typedef enum __apa_exception{
        __apa_exception_e00 = 0, //0 No driving interuption
        __apa_exception_e01,// 1 Recoverable interruption
        __apa_exception_e02,// 2 Vehicle Speed invalid or timeout
        __apa_exception_e03,// 3 Steering Wheel Angle Req exceeds limits
        __apa_exception_e04,// 4 Steering Wheel Angle Speed Req exceeds limits
        __apa_exception_e05,// 5 Steering Wheel Angle invalid or timeout
        __apa_exception_e06,// 6 HAD control signal invalid or timeout
        __apa_exception_e07,// 7 CAN Bus Off
        __apa_exception_e08,// 8 Steering Wheel Angle speed exceeds limits when in control
        __apa_exception_e09,// 9 EPS internal failure with limited steering assistance
        __apa_exception_e10,// 10 Gear signal invalid or timeout
        __apa_exception_e11,// 11 EPS control Req received when in contol
        __apa_exception_e12,// 12 Difference of the two neighboring Steering Wheel Angle Req signals exceeds limits
        __apa_exception_e13,// 13 Difference of Steering Wheel Angle Req and Steering Wheel Angle exceeds limits
        __apa_exception_e14,// 14 Vehicle Speed exceeds limits when in control
        __apa_exception_e15,// 15 EPS system critical failure,no steering assistance
        __apa_exception_e16,// 16 EPS control active received without handshaking
        __apa_exception_e17,// 17 Handshaking timeout
        __apa_exception_e18,// 18 Difference of the first Steering Wheel Angle Req signal and Steering Wheel Angle exceeds limits
        __apa_exception_e19,// 19 Reserved
        __apa_exception_e20,// 20 Reserved
        __apa_exception_e21,// 21 Reserved
        __apa_exception_e22,// 22 Reserved
        __apa_exception_e23,// 23 Reserved
        __apa_exception_e24,// 24 Reserved
        __apa_exception_e25,// 25 Reserved
        __apa_exception_e26,// 26 Reserved
        __apa_exception_e27,// 27 Reserved
        __apa_exception_e28,// 28 Reserved
        __apa_exception_e29,// 29 Reserved
        __apa_exception_e30,// 30 Reserved
        __apa_exception_e31,// 31 Reserved
    }APA_EXCEPTION;

    typedef enum __lka_state{
        __lka_state_Temporary_inhibit = 0,
        __lka_state_Available_for_control,
        __lka_state_Active,
        __lka_state_Permanently_fail,
        __lka_state_Not_Configured,
        __lka_state_Reserved1,
        __lka_state_Reserved2,
        __lka_state_Reserved3
    }LKA_STATE;

public:
    // EPS1_Checksum	  	     start bit:0    len:8   facor:1       offset:0       min:0       max:255     unit:check
    // EPS1_OverlayInputTorque	 start bit:8    len:11  facor:0.01    offset:-10     min:-10     max:10      unit:Nm
    double overlay_input_torque(const uint8_t* const data, int len);
    // EPS1_APAErrorStatus	     start bit:22   len:1   facor:1       offset:0       min:0       max:1       unit:
    APA_ERROR apa_error_sts(const uint8_t* const data, int len);
    // EPS1_APARequestFeedback   start bit:23   len:1   facor:1       offset:0       min:0       max:1       unit:
    APA_STATE apa_request_feedback(const uint8_t* const data, int len);
    // EPS1_ElectricLoad	     start bit:24   len:8   facor:0.5     offset:0       min:0       max:120     unit:A
    double electric_load(const uint8_t* const data, int len);
    // EPS1_APAAbortFeedback     start bit:32   len:5   facor:1       offset:0       min:0       max:31      unit:
    APA_EXCEPTION apa_abort_feedback(const uint8_t* const data, int len);
    // EPS1_LKAStatus            start bit:37   len:3   facor:1       offset:0       min:0       max:7       unit:
    LKA_STATE lka_sts(const uint8_t* const data, int len);
    // EPS1_HandSteeringTorque   start bit:48   len:11  facor:0.01    offset:-10     min:-10     max:10      unit:Nm
    double head_steering_torque(const uint8_t* const data, int len);
    // EPS1_LiveCounter	         start bit:60   len:4   facor:1       offset:0       min:0       max:15      unit:count
    int live_counter(const uint8_t* const data, int len);


};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif


// 0 No driving interuption
// 1 Recoverable interruption
// 2 Vehicle Speed invalid or timeout
// 3 Steering Wheel Angle Req exceeds limits
// 4 Steering Wheel Angle Speed Req exceeds limits
// 5 Steering Wheel Angle invalid or timeout
// 6 HAD control signal invalid or timeout
// 7 CAN Bus Off
// 8 Steering Wheel Angle speed exceeds limits when in control
// 9 EPS internal failure with limited steering assistance
// 10 Gear signal invalid or timeout
// 11 EPS control Req received when in contol
// 12 Difference of the two neighboring Steering Wheel Angle Req signals exceeds limits
// 13 Difference of Steering Wheel Angle Req and Steering Wheel Angle exceeds limits
// 14 Vehicle Speed exceeds limits when in control
// 15 EPS system critical failure,no steering assistance
// 16 EPS control active received without handshaking
// 17 Handshaking timeout
// 18 Difference of the first Steering Wheel Angle Req signal and Steering Wheel Angle exceeds limits
// 19 Reserved
// 20 Reserved
// 21 Reserved
// 22 Reserved
// 23 Reserved
// 24 Reserved
// 25 Reserved
// 26 Reserved
// 27 Reserved
// 28 Reserved
// 29 Reserved
// 30 Reserved
// 31 Reserved
