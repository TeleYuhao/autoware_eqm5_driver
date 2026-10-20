#ifndef __CAN_PARSE_0210_H__
#define __CAN_PARSE_0210_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_VCU1_0210: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x0210};

    /**
     * @brief 解析方向盘角度 start 8, len 14, factor 0.1, offset -600, min -600, max 600
     * 
     * @param data can数据指针
     * @param len 
     * @return int16_t 单位 deg
     */
    int16_t steering_angle(const uint8_t* const data, const int len);

    /**
     * @brief 解析方向盘转速 start 22, len 14, factor 0.1, offset -600, min -600, max 600
     * 
     * @param data can数据指针
     * @param len
     * @return int16_t 单位 deg/s
     */
     int16_t steering_speed(const uint8_t* const data, const int len);

    /**
     * @brief 解析方向盘扭矩 start 36, len 11, factor 0.01, offset -10, min -10, max 10
     *  
     * @param data can数据指针
     * @param len 
     * @return float 单位 Nm
     */
    float hand_steering_torque(const uint8_t* const data, const int len);
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif