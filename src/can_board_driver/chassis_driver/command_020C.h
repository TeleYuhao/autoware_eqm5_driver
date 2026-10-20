#ifndef __CAN_PARSE_020C_H__
#define __CAN_PARSE_020C_H__
#include "chassis.h"

namespace drivers{
namespace canbus{
namespace chassis{
class Command_ACS1_020C: public ChassisCommand 
{
public:
    static constexpr int32_t ID{0x020C};

    /**
     * @brief 解析刹车线控标志 start 24, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 刹车线控标志 0-未激活 1-激活 2-保留 3-保留
     */
    uint8_t braking_auto_control_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析刹车系统故障 start 44, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 刹车系统故障 0-无故障 1-ESP故障 2-SS故障 3-HCU故障
     */
    uint8_t braking_failure_status(const uint8_t* const data, const int len);
     
    /**
     * @brief 解析刹车人工接管标志 start 26, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 刹车人工接管标志 0-未激活 1-临时激活 2-激活 3-保留
     */
    uint8_t braking_takeover_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析加速线控标志 start 16, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 加速线控标志 0-未激活 1-激活 2-保留 3-保留
     */
    uint8_t driving_auto_control_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析加速系统故障 start 42, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 加速系统故障 0-无故障 1-HCU故障 2-保留 3-保留
     */
    uint8_t driving_failure_status(const uint8_t* const data, const int len);
     
    /**
     * @brief 解析加速人工接管标志 start 18, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 加速人工接管标志 0-未激活 1-临时激活 2-激活 3-保留
     */
    uint8_t driving_takeover_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析转向线控标志 start 8, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 转向线控标志 0-未激活 1-激活 2-保留 3-保留
     */
    uint8_t steering_auto_control_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析转向系统故障 start 42, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 转向系统故障 0-无故障 1-EPS故障 2-SAS故障 3-APA故障
     */
    uint8_t steering_failure_status(const uint8_t* const data, const int len);
     
    /**
     * @brief 解析转向人工接管标志 start 10, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 转向人工接管标志 0-未激活 1-临时激活 2-激活 3-保留
     */
    uint8_t steering_takeover_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析档位线控标志 start 32, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 档位线控标志 0-未激活 1-激活 2-保留 3-保留
     */
    uint8_t gear_auto_control_status(const uint8_t* const data, const int len);

    /**
     * @brief 解析档位系统故障 start 46, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 档位系统故障 0-无故障 1-EGSM故障 2-HCU故障 3-保留
     */
    uint8_t gear_failure_status(const uint8_t* const data, const int len);
     
    /**
     * @brief 解析档位人工接管标志 start 34, len 2, factor 1, offset 0, min 0, max 3
     * 
     * @param data can数据指针
     * @param len 
     * @return uint8_t 档位人工接管标志 0-未激活 1-临时激活 2-激活 3-保留
     */
    uint8_t gear_takeover_status(const uint8_t* const data, const int len);
    
};
} // namespace chassis
} // namespace canbus
} // namespace drivers
#endif