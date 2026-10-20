#include "common.h"
#include "command_03A1.h"
namespace drivers{
namespace canbus{
namespace chassis{

double Command_VCU1_03A1::steer_angle(const uint8_t* const data, int len)
{
    uint32_t b1 = data[1];
    uint32_t b2 = data[2] & 0x3f;
    uint32_t val = b2 << 8 | b1;
    double res = val * 0.1 - 600.0;
    return res;
}

double Command_VCU1_03A1::steer_speed(const uint8_t* const data, int len)
{
    uint32_t b1 = data[3];
    uint32_t b2 = data[4] & 0x3f;
    uint32_t val = b2 << 8 | b1;
    double res = val * 0.1 - 600;
    return res;
}

int Command_VCU1_03A1::actual_gear(const uint8_t* const data, int len)
{
    uint32_t b1 = data[5] & 0x0f;
    int res = b1;
    return res;
}

int Command_VCU1_03A1::lever_info(const uint8_t* const data, int len)
{
    uint32_t b1 = data[5] & 0xf0;
    int res = b1 >> 4;
    return res;
}
    
int Command_VCU1_03A1::gear_lever_position(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6] & 0x07;
    int res = b1;
    return res;
}
    
int Command_VCU1_03A1::gear_park_button(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6] & 0x08;
    int res = b1 >> 3;
    return res;
}

int Command_VCU1_03A1::gear_security_button(const uint8_t* const data, int len)
{
    uint32_t b1 = data[6] & 0x10;
    int res = b1 >> 4;
    return res;
}

int Command_VCU1_03A1::epb_switch(const uint8_t* const data, int len)
{
    uint32_t b1 = data[7] & 0x03;
    int res = b1;
    return res;
}
//VCU1_EPBStatus
//start bit:58	len:2	factor:1	offset:0	min:0	max:3
//（协议文档未记载；2026-10-16 实车 candump 证实为 EPB 状态：0=释放 1=执行中 2=锁止）
int Command_VCU1_03A1::epb_status(const uint8_t* const data, int len)
{
    uint32_t b1 = data[7] & 0x0C;
    int res = b1 >> 2;
    return res;
}
//VCU1_LiveCounter
//start bit:60	len:4	factor:1	offset:0	min:0	max:15
int Command_VCU1_03A1::live_counter(const uint8_t* const data, int len)
{
    uint32_t b1 = data[7] & 0xF0;
    int res = b1 >> 4;
    return res;
}

}//namespace chassis
} //namespace canbus
} //namespace drivers