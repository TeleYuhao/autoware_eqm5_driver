#!/bin/bash
# can_board_driver selftest：
#   1) ACU1 0x301 编码（PDF 0x301 bit 布局：油门@8 压力@38）
#   2) ACU3 0x303 只允许动协议定义的位（byte1 低4位 / byte2 低2位 / byte7 高4位）
# 用法：./selftest.sh   （仅依赖 g++，无需 ROS）
set -e
cd "$(dirname "$0")"
cat > /tmp/cbd_selftest.cpp <<'EOF'
#include <cassert>
#include <cstdio>
#include <cstring>
#include "chassis_driver/command_0301.h"
#include "chassis_driver/command_0303.h"
using namespace drivers::canbus::chassis;
static void enc(Command_ACU1_0301& a, uint8_t* buf){ a.UpdateData(buf); }
static uint8_t xor_b1_7(const uint8_t* d){ uint8_t c=0; for(int i=1;i<8;i++) c^=d[i]; return c; }
int main(){
    uint8_t d[8];
    Command_ACU1_0301 a;
    // 50% 油门 + 5MPa 制动 + Throttle/Pressure 请求 + 档位D + EPB Release + counter 5
    a.drive_throttle_request(50.0)->brake_deceleration_request(-5.0)
     ->drive_control_state(Command_ACU1_0301::drive_control_state_Throttle_Request)
     ->brake_control_state(Command_ACU1_0301::brake_control_state_Pressure_Request)
     ->gear_control_state(Command_ACU1_0301::gear_control_state_Request)
     ->gear_request(Command_ACU1_0301::gearing_request_D)
     ->epb_request(Command_ACU1_0301::epb_request_Release)
     ->live_counter(5);
    enc(a,d);
    // 期望：油门 raw500=0x1F4(0xF4,+0x01)；压力 raw500 低2位→byte4.6=0，高8位 0x7D→byte5
    const uint8_t exp[8]={0xA3,0xF4,0x01,0x00,0x00,0x7D,0x7A,0x51};
    for(int i=0;i<8;i++) if(d[i]!=exp[i]){
        printf("FAIL byte%d: got %#x want %#x\n",i,d[i],exp[i]); return 1; }
    // 满量程：油门100% raw1000(0xE8,+3)；压力10MPa raw1000(0x00,+0xFA)
    a.Reset();
    a.drive_throttle_request(100.0)->brake_deceleration_request(-10.0)->live_counter(0);
    enc(a,d);
    assert(d[1]==0xE8 && (d[2]&0x03)==0x03);
    assert(d[5]==0xFA && (d[4]&0xC0)==0x00);
    printf("0301 encode OK\n");

    // ---- 0x303 保留位守卫：协议只定义 bit8转向灯/bit10大灯/bit16前雨刮/bit60计数 ----
    Command_ACU3_0303 l;
    l.steering_lamp_request(Command_ACU3_0303::__steering_lamp_request_Right_On)
     ->beam_lamp_request(Command_ACU3_0303::__beam_lamp_request_High_Beam)
     ->front_wiper_request(Command_ACU3_0303::__wiper_request_High_Speed)
     ->live_counter(9);
    l.UpdateData(d);
    if(d[1]&0xF0 || d[2]&0xFC || d[3] || d[4] || d[5] || d[6] || (d[7]&0x0F)){
        printf("FAIL 0303 wrote reserved bits: %02X %02X %02X %02X %02X %02X %02X\n",
               d[1],d[2],d[3],d[4],d[5],d[6],d[7]); return 1; }
    if(d[1]!=0x0E || d[2]!=0x03 || d[7]!=0x90){   // 转向灯2 | 大灯3<<2=0x0E ; 前雨刮3 ; counter9<<4
        printf("FAIL 0303 value: %02X %02X %02X\n",d[1],d[2],d[7]); return 1; }
    if(d[0]!=xor_b1_7(d)){ printf("FAIL 0303 checksum\n"); return 1; }
    printf("0303 reserved-bits OK\n");
    return 0;
}
EOF
g++ -std=c++14 -I. /tmp/cbd_selftest.cpp chassis_driver/command_0301.cpp \
    chassis_driver/command_0303.cpp \
    chassis_driver/byte.cc chassis_driver/chassis.cpp chassis_driver/common.cpp -o /tmp/cbd_selftest
/tmp/cbd_selftest
