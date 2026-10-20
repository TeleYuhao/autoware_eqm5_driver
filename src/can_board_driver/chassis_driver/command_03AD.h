#ifndef __CAN_PARSE_03AD_H__
#define __CAN_PARSE_03AD_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_BCM1_03AD: public ChassisCommand
{
public:
    static constexpr int32_t ID{0x3AD};
    typedef enum _door_lock_sts{
        _door_lock_sts_Lock,
        _door_lock_sts_Unlock,
        _door_lock_sts_Reserved1,
        _door_lock_sts_Reserved2
    }DoorLockState;

    typedef enum _door_state{
        _door_state_Close,
        _door_state_Open
    }DoorState;

    typedef enum _steering_light_sts{
        _steering_light_sts_Off,
        _steering_light_sts_Left_On,
        _steering_light_sts_Right_On,
        _steering_light_sts_Reserved
    }SteerLightState;

    typedef enum _light_sts{
        _light_sts_Off,
        _light_sts_On,
        _light_sts_Reserved1,
        _light_sts_Reserved2
    }LightState;

    typedef enum _wiper_sts{
        _wiper_sts_Off,
        _wiper_sts_Tip,
        _wiper_sts_Interval_or_Auto_lever,
        _wiper_sts_Low_Speed,
        _wiper_sts_High_Speed,
        _wiper_sts_Reserved1,
        _wiper_sts_Reserved2,
        _wiper_sts_Reserved3
    }WiperState; 

    typedef enum _wiper_speed{
    _wiper_speed_0, //No wipe
    _wiper_speed_1, //42 times/min
    _wiper_speed_2, //45 times/min
    _wiper_speed_3, //48 times/min
    _wiper_speed_4, //51 times/min
    _wiper_speed_5, //54 times/min
    _wiper_speed_6, //57 times/min
    _wiper_speed_7 //60 times/min
    }WiperSpeed;

    typedef enum _switch_sts{
        _switch_sts_Inactive,
        _switch_sts_Active
    }SwitchState;
    typedef enum _mirror_fold_sts{
        _mirror_fold_sts_Unfold,
        _mirror_fold_sts_Fold,
        _mirror_fold_sts_Reserved1,
        _mirror_fold_sts_Reserved2
    }MirrorFoldState;

    typedef enum _driver_side_buckle{
        _driver_side_buckle_Unbuckled,
        _driver_side_buckle_Buckled,
        _driver_side_buckle_Reserved1,
        _driver_side_buckle_Reserved2
    }DriverSideBuckle; 
public:
// BCM1_Checksum                0   8   1   0   0   255
// BCM1_DriverDoorLockSt        8   2   1   0   0   3
DoorLockState driver_door_lock_sts(const uint8_t* const data, int len);
// BCM1_PassengerDoorLockSt     10  2   1   0   0   3
DoorLockState passenger_door_lock_sts(const uint8_t* const data, int len);
// BCM1_RLDoorLockSt            12  2   1   0   0   3
DoorLockState rl_door_lock_sts(const uint8_t* const data, int len);
// BCM1_RRDoorLockSt            14  2   1   0   0   3
DoorLockState rr_door_lock_sts(const uint8_t* const data, int len);
// BCM1_DriverDoorSt            16  1   1   0   0   1
DoorState driver_door_sts(const uint8_t* const data, int len);
// BCM1_PassengerDoorSt         17  1   1   0   0   1
DoorState passenger_door_sts(const uint8_t* const data, int len);
// BCM1_RLDoorSt                18  1   1   0   0   1
DoorState rl_door_sts(const uint8_t* const data, int len);
// BCM1_RRDoorSt                19  1   1   0   0   1
DoorState rr_door_sts(const uint8_t* const data, int len);
// BCM1_EngHoodSt               20  1   1   0   0   1
DoorState engine_hood_sts(const uint8_t* const data, int len);
// BCM1_LuggageDoorSt           21  1   1   0   0   1
DoorState luggage_door_sts(const uint8_t* const data, int len);
// BCM1_SteeringLightSt         24  2   1   0   0   3
SteerLightState steering_light_sts(const uint8_t* const data, int len);
// BCM1_HazardLightSt           26  2   1   0   0   3
LightState hazard_light_sts(const uint8_t* const data, int len);
// BCM1_LowBeamSt               28  2   1   0   0   3
LightState low_beam_sts(const uint8_t* const data, int len);
// BCM1_HighBeamSt              30  2   1   0   0   3
LightState high_beam_sts(const uint8_t* const data, int len);
// BCM1_PositionLightSt         32  2   1   0   0   3
LightState position_light_sts(const uint8_t* const data, int len);
// BCM1_WiperStatus             34  3   1   0   0   7
WiperState wiper_sts(const uint8_t* const data, int len);
// BCM1_WiperSpeed              37  3   1   0   0   7
WiperSpeed wiper_speed(const uint8_t* const data, int len);
// BCM1_MainSwitch              40  1   1   0   0   1
SwitchState main_switch(const uint8_t* const data, int len);
// BCM1_CancelSwitch            41  1   1   0   0   1
SwitchState cancel_switch(const uint8_t* const data, int len);
// BCM1_IncreaseSpeedSwitch     42  1   1   0   0   1
SwitchState inc_speed_switch(const uint8_t* const data, int len);
// BCM1_DecreaseSpeedSwitch     43  1   1   0   0   1
SwitchState dec_speed_switch(const uint8_t* const data, int len);
// BCM1_IncreaseDistanceSwitch  44  1   1   0   0   1
SwitchState inc_dis_switch(const uint8_t* const data, int len);
// BCM1_DecreaseDistanceSwitch  45  1   1   0   0   1
SwitchState dec_dis_switch(const uint8_t* const data, int len);
// BCM1_MirrorFoldSt_FL	Intel   48  2   1   0   0   3
MirrorFoldState mirror_fold_sts_fl(const uint8_t* const data, int len);
// BCM1_MirrorFoldSt_FR	Intel   50  2   1   0   0   3
MirrorFoldState mirror_fold_sts_fr(const uint8_t* const data, int len);
// BCM1_DriverSideBuckle        52  2   1   0   0   3
DriverSideBuckle driver_side_buckle(const uint8_t* const data, int len);
// BCM1_LiveCounter             60  4   1   0   0   15
int live_counter(const uint8_t* const data, int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif