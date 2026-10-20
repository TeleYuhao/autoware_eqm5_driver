#ifndef __CAN_PARSE_0212_H__
#define __CAN_PARSE_0212_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_VCU3_0212: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x0212};

public:
    typedef enum _lever_info
    {
        lever_P = 0,
        lever_R,
        lever_N,
        lever_D,
        lever_S,
        lever_M,
        lever_W,
        lever_E,
        lever_B,
        lever_no_connection = 14,
        lever_invalid_value
    }LeverInfo;

    typedef enum _gear_lever_position
    {
        gear_lever_position_0 = 0,
        gear_lever_position_add1,
        gear_lever_position_add2,
        gear_lever_position_sub1,
        gear_lever_position_sub2,
        gear_lever_position_invalid_value = 7
    }GearLeverPosition;

public:
    /**
     * @brief 解析当前档位状态 start 8, len 4, factor 1, offset 0, min 0, max 15
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 
     */
    uint8_t lever_info(const uint8_t* const data, const int len);

    /**
     * @brief 解析档杆移动位置 start 16, len 3, factor 1, offset 0, min 0, max 7
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 
     */
    uint8_t gear_lever_position(const uint8_t* const data, const int len);

    /**
     * @brief 解析档杆锁按钮状态 start 20, len 1, factor 1, offset 0, min 0, max 1
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 
     */
    uint8_t gear_sucurity_button(const uint8_t* const data, const int len);

    /**
     * @brief 解析驻车按钮状态 start 21, len 1, factor 1, offset 0, min 0, max 1
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 
     */
    uint8_t gear_park_button(const uint8_t* const data, const int len);

    /**
     * @brief 解析油门电压 start 32, len 11, factor 1, offset 0, min 0, max 2000
     * 
     * @param data can数据指针
     * @param len 
     * @return int 
     */
    int throttle_voltage(const uint8_t* const data, const int len);

// private:
//     LeverInfo m_lever_info;                         // 当前档杆状态
//     GearLeverPosition m_gear_lever_position;        // 档杆移动位置
//     uint8_t m_gear_sucurity_button;                 // 档杆锁按钮状态 0 未按下 1 按下
//     uint8_t m_gear_park_button;                     // 档杆驻车按钮状态 0 未按下 1 按下
//     uint16_t m_throttle_voltage;                    // 油门电压 0~2000 单位:mv
};

}//namespace chassis
} //namespace canbus
} //namespace drivers

#endif