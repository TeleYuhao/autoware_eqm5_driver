#ifndef __CAN_PARSE_0211_H__
#define __CAN_PARSE_0211_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_VCU2_0211: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x0211};

    /**
     * @brief 解析加速踏板开度 start 8, len 8, factor 0.4, offset 0, min 0, max 100
     * 
     * @param data can数据指针
     * @param len 
     * @return float 加速踏板开度，单位 %
     */
    float accel_pedal_position(const uint8_t* const data, const int len);

    /**
     * @brief 解析当前车速 start 24, len 15, factor 0.01, offset 0, min 0, max 300
     * 
     * @param data can数据指针
     * @param len 
     * @return float 当前车速，单位m/s
     */
    float vehicle_speed(const uint8_t* const data, const int len);

    /**
     * @brief 解析刹车踏板是否踩下 start 52, len 2, factor 1, offset 0, min 0, max 3
     *  
     * @param data can数据指针
     * @param len 
     * @return uint8_t 刹车踏板是否踩下，0：未踩下，1：踩下，2：保留，3：错误
     */
    uint8_t break_pedal_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析刹车主缸压力，单位bar start 40, len 11, factor 0.1, offset 0, min 0, max 200
     * 
     * @param data can数据指针
     * @param len 
     * @return float 刹车主缸压力，单位bar 最大值200
     */
    float master_cylinder_pressure(const uint8_t* const data, const int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif