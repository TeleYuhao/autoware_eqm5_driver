#include "command_03AD.h"
namespace drivers{
namespace canbus{
namespace chassis{
// BCM1_DriverDoorLockSt        8   2   1   0   0   3
Command_BCM1_03AD::DoorLockState Command_BCM1_03AD::driver_door_lock_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1] & 0x03;
    return static_cast<DoorLockState>(b1);
}
// BCM1_PassengerDoorLockSt     10  2   1   0   0   3
Command_BCM1_03AD::DoorLockState Command_BCM1_03AD::passenger_door_lock_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x0c) >> 2;
    return static_cast<DoorLockState>(b1);
}
// BCM1_RLDoorLockSt            12  2   1   0   0   3
Command_BCM1_03AD::DoorLockState Command_BCM1_03AD::rl_door_lock_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0x30) >> 4;
    return static_cast<DoorLockState>(b1);
}
// BCM1_RRDoorLockSt            14  2   1   0   0   3
Command_BCM1_03AD::DoorLockState Command_BCM1_03AD::rr_door_lock_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[1] & 0xc0) >> 6;
    return static_cast<DoorLockState>(b1);
}
// BCM1_DriverDoorSt            16  1   1   0   0   1
Command_BCM1_03AD::DoorState Command_BCM1_03AD::driver_door_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x01);
    return static_cast<DoorState>(b1);
}
// BCM1_PassengerDoorSt         17  1   1   0   0   1
Command_BCM1_03AD::DoorState Command_BCM1_03AD::passenger_door_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x02) >> 1;
    return static_cast<DoorState>(b1);
}
// BCM1_RLDoorSt                18  1   1   0   0   1
Command_BCM1_03AD::DoorState Command_BCM1_03AD::rl_door_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x04) >> 2;
    return static_cast<DoorState>(b1);
}
// BCM1_RRDoorSt                19  1   1   0   0   1
Command_BCM1_03AD::DoorState Command_BCM1_03AD::rr_door_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x08) >> 3;
    return static_cast<DoorState>(b1);
}
// BCM1_EngHoodSt               20  1   1   0   0   1
Command_BCM1_03AD::DoorState Command_BCM1_03AD::engine_hood_sts(const uint8_t* const data, int len)
{

    uint32_t b1 = (data[2] & 0x10) >> 4;
    return static_cast<DoorState>(b1);
}
// BCM1_LuggageDoorSt           21  1   1   0   0   1
Command_BCM1_03AD::DoorState Command_BCM1_03AD::luggage_door_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[2] & 0x20) >> 5;
    return static_cast<DoorState>(b1);
}
// BCM1_SteeringLightSt         24  2   1   0   0   3
Command_BCM1_03AD::SteerLightState Command_BCM1_03AD::steering_light_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = data[3] & 0x03;
    return static_cast<SteerLightState>(b1);
}
// BCM1_HazardLightSt           26  2   1   0   0   3
Command_BCM1_03AD::LightState Command_BCM1_03AD::hazard_light_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0x0c) >> 2;
    return static_cast<LightState>(b1);
}
// BCM1_LowBeamSt               28  2   1   0   0   3
Command_BCM1_03AD::LightState Command_BCM1_03AD::low_beam_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0x30) >> 4;
    return static_cast<LightState>(b1);
}
// BCM1_HighBeamSt              30  2   1   0   0   3
Command_BCM1_03AD::LightState Command_BCM1_03AD::high_beam_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[3] & 0xc0) >> 6;
    return static_cast<LightState>(b1);
}
// BCM1_PositionLightSt         32  2   1   0   0   3
Command_BCM1_03AD::LightState Command_BCM1_03AD::position_light_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0x03);
    return static_cast<LightState>(b1);
}
// BCM1_WiperStatus             34  3   1   0   0   7
Command_BCM1_03AD::WiperState Command_BCM1_03AD::wiper_sts(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0x1c) >> 2;
    return static_cast<WiperState>(b1);
}
// BCM1_WiperSpeed              37  3   1   0   0   7
Command_BCM1_03AD::WiperSpeed Command_BCM1_03AD::wiper_speed(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[4] & 0xe0) >> 5;
    return static_cast<WiperSpeed>(b1);
}
// BCM1_MainSwitch              40  1   1   0   0   1
Command_BCM1_03AD::SwitchState Command_BCM1_03AD::main_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x01);
    return static_cast<SwitchState>(b1);
}
// BCM1_CancelSwitch            41  1   1   0   0   1
Command_BCM1_03AD::SwitchState Command_BCM1_03AD::cancel_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x02) >> 1;
    return static_cast<SwitchState>(b1);
}
// BCM1_IncreaseSpeedSwitch     42  1   1   0   0   1
Command_BCM1_03AD::SwitchState Command_BCM1_03AD::inc_speed_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x04) >> 2;
    return static_cast<SwitchState>(b1);
}
// BCM1_DecreaseSpeedSwitch     43  1   1   0   0   1
Command_BCM1_03AD::SwitchState Command_BCM1_03AD::dec_speed_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x08) >> 3;
    return static_cast<SwitchState>(b1);
}
// BCM1_IncreaseDistanceSwitch  44  1   1   0   0   1
Command_BCM1_03AD::SwitchState Command_BCM1_03AD::inc_dis_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x10) >> 4;
    return static_cast<SwitchState>(b1);
}
// BCM1_DecreaseDistanceSwitch  45  1   1   0   0   1
Command_BCM1_03AD::SwitchState Command_BCM1_03AD::dec_dis_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[5] & 0x20) >> 5;
    return static_cast<SwitchState>(b1);
}
// BCM1_MirrorFoldSt_FL	Intel   48  2   1   0   0   3
Command_BCM1_03AD::MirrorFoldState Command_BCM1_03AD::mirror_fold_sts_fl(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6] & 0x03;
    return static_cast<MirrorFoldState>(b1);
}
// BCM1_MirrorFoldSt_FR	Intel   50  2   1   0   0   3
Command_BCM1_03AD::MirrorFoldState Command_BCM1_03AD::mirror_fold_sts_fr(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[6] & 0x0c) >> 2;
    return static_cast<MirrorFoldState>(b1);
}
// BCM1_DriverSideBuckle        52  2   1   0   0   3
Command_BCM1_03AD::DriverSideBuckle Command_BCM1_03AD::driver_side_buckle(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[6] & 0x30) >> 4;
    return static_cast<DriverSideBuckle>(b1);
}
// BCM1_LiveCounter             60  4   1   0   0   15
int Command_BCM1_03AD::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = (data[7] & 0xf0) >> 4;
    return b1;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers