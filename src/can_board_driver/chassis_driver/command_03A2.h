#ifndef __CAN_PARSE_03A2_H__
#define __CAN_PARSE_03A2_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_VCU2_03A2: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x3A2};
    Command_VCU2_03A2(){};
    
    //VCU2_MasterCylinderPressure
    //start bit:8	len:11	factor:0.1	offset:0	min:0	max:200	unit:bar
    double master_cylinder_pressure(const uint8_t* const data, int len);
    
    //VCU2_CDDS_Status
    //start bit:19	len:1	factor:1	offset:0	min:0	max:1	
    int cdds_status(const uint8_t* const data, int len);
    
    //VCU2_BrakePedalSt	
    //start bit:20	len:2	factor:1	offset:0	min:0	max:3	
    int brake_pedal_status(const uint8_t* const data, int len);
    
    //VCU2_ThrottleVoltage
    //start bit:22	len:10	factor:2	 offset:0	min:0	max:2000	unit:mV
    int throttle_voltage(const uint8_t* const data, int len);

    //VCU2_AccelPedalPosition
    //start bit:32	len:8	factor:0.4	 offset:0	min:0	max:100	    unit: %
    double acc_pedal_position(const uint8_t* const data, int len);
    
    //VCU2_CalAccelerationPedalPosition	
    //start bit:40	len:8	factor:0.4	 offset:0	min:0	max:100	    unit: %
    double cal_acceleration_pedal_position(const uint8_t* const data, int len);
    
    //VCU2_IndicatedDriverTorq
    //start bit:48	len:12	factor:0.25	 offset:0	min:0	max:1000	unit:Nm
    double driver_torque(const uint8_t* const data, int len);
    //VCU2_LiveCounter	
    //start bit:60	len:4	factor:1	 offset:0	min:0	max:15	    unit:count
    int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif