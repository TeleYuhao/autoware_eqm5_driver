// can_board_driver 主程序（重建版，2026-10）
//
// 依据（2026-03-13 车机构建的源码已被 rm_code.sh 删除，本文件按以下材料重建）：
//   1. 《eqm5-1 自动驾驶说明》1.3 线控底盘 CAN 协议：
//      反馈 VCU1 0x3A1 / VCU2 0x3A2 / ABS1 0x3A3 / ESC1 0x3AA / CDS1 0x3AC /
//      BCM1 0x3AD / GW1 0x3AE；控制 ACU1 0x301 / ACU2 0x302 / ACU3 0x303，10ms 周期。
//   2. 车机 2026-03-13 构建 can_board_driver_node 的反汇编行为：
//      发送 0x301（纵向/档位/EPB 合一）+ 0x302（转向）+ 0x303（灯光）；
//      BCM1 MainSwitch==1 时置自动模式；使能标志由 mutex 保护；
//      SendCanTxMsg 内固定 Write(data, 8, id)。
//   3. 协议文档 5.5/5.6：MainSwitch+拨杆进入自动驾驶；
//      制动踏板/静止切档为永久接管，油门为临时接管（由 VCU 自行恢复）。
//
// 反馈解析复用本包 chassis_driver 中与 2026-03 构建一致的 03Ax 解析器；
// 0x301 编码器已按协议修正（制动压力 bit38，见 command_0301.cpp）。
//
// 2026-10-26/28 实车修正（并跑原版驱动比对验证，见 vehicle_test_driver 会话）：
//   - MainSwitch/Cancel 为瞬时按钮、模式由底盘锁存，"MainSwitch==1 置自动"的
//     逐帧跟随语义作废（松开即退出 + 底盘未激活时网关屏蔽致自举死锁）；
//   - 线控状态判定加入 CDS1 状态机过渡态；补齐 Actuator.acc/soc/door。

#include "can_board_driver.h"
#include "csignal"
#include <algorithm>

#include "chassis_driver/command_0301.h"
#include "chassis_driver/command_0302.h"
#include "chassis_driver/command_0303.h"
#include "chassis_driver/common.h"
#include <thread>

#include "chassis_driver/command_03A1.h"
#include "chassis_driver/command_03A2.h"
#include "chassis_driver/command_03A3.h"
#include "chassis_driver/command_03AA.h"
#include "chassis_driver/command_03AC.h"
#include "chassis_driver/command_03AD.h"
#include "chassis_driver/command_03AE.h"

// 与车机 2026-03 构建一致的遗留宏（当前 SocketCAN 直连，不使用）
#define CANBOARD_TX_IP "172.31.205.2"
#define CANBOARD_TX_PORT 23400
#define CAN_MSG_DATA_MAX_LEN 64

// 上位机指令有效期：eqm5_vehicle_interface 看门狗 0.5s 补发零指令，
// 超过该时长未收到有效指令即释放执行器（No_Request），模式位保持不变
#define CMD_FRESH_MS 500
// /actuator 发布周期（协议文档 4.6：帧率 10Hz）
#define ACTUATOR_PUB_PERIOD_MS 100

bool is_run;

CanBoardDriver::CanBoardDriver(rclcpp::Node::SharedPtr nh): m_control_take_over_flag(0)
// 初始 0（愿意自动）：否则从未按过 MainSwitch 前永远不发帧，自举死锁。
// 进入自动由 cmd_fresh 把关；踩刹车/Cancel/CDS1 接管随时可置 1。
{
    m_node = nh;
    nh->declare_parameter<bool>("radar_calibration_mode", false);
    radar_calibration_mode_ = nh->get_parameter("radar_calibration_mode").as_bool();

    nh->declare_parameter<std::string>("cancom", "can0");
    m_cancom = nh->get_parameter("cancom").as_string();

    // control_mode: 0-自动驾驶(横+纵) 1-纵向标定(不控横向) 2-横向标定(不控纵向)
    nh->declare_parameter<int>("control_mode", 0);
    m_control_mode = nh->get_parameter("control_mode").as_int();

    // rx_only: true=只解析反馈不发送任何控制帧(与原版驱动并跑对比用)
    nh->declare_parameter<bool>("rx_only", false);
    m_rx_only = nh->get_parameter("rx_only").as_bool();

    std::cout << "m_control_mode:" << m_control_mode << "      m_cancom:" << m_cancom
              << "      rx_only:" << (m_rx_only ? "true(只听不发)" : "false") << std::endl;

    // 订阅上位机纵向/横向指令
    sub_controllon = nh->create_subscription<common_msgs_humble::msg::Controllon>
    ("controllon", 1000,
    [this](const common_msgs_humble::msg::Controllon::SharedPtr msg)
    {
        this->CbControllon(msg);
    });

    sub_controllat = nh->create_subscription<common_msgs_humble::msg::Controllat>
    ("controllat", 1000,
    [this](const common_msgs_humble::msg::Controllat::SharedPtr msg)
    {
        this->CbControllat(msg);
    });

    pub_actuator = nh->create_publisher<common_msgs_humble::msg::Actuator>("actuator", 10);

    m_canbus = new CanbusDevice(m_cancom.c_str());
    int l_ret = m_canbus->Init();
    if (l_ret != 0)
    {
        std::cerr << "[can_board_driver] CanbusDevice init FAILED on " << m_cancom
                  << ", CAN I/O unavailable" << std::endl;
    }

    auto l_tmp = std::thread(&CanBoardDriver::ProcessCan, this);
    l_tmp.detach();
}

CanBoardDriver::~CanBoardDriver()
{
    if (m_canbus != nullptr)
    {
        delete m_canbus;  // CanbusDevice 析构内 close(m_can_fd)
        m_canbus = nullptr;
    }
}


void signal_handler(int signo) {
    if (signo == SIGINT) {
        rclcpp::shutdown();
        exit(signo);
    }
}

void CanBoardDriver::ProcessCan()
{
    is_run = true;
    signal(SIGINT, signal_handler);

    std::thread thread_proc_sending_can_msg(&CanBoardDriver::ProcSendingCanMsg, this);

    unsigned char data[8] = {0};
    int len = 0, msg_id = 0;
    while (rclcpp::ok())
    {
        len = 0;
        msg_id = 0;
        m_canbus->Read(data, len, msg_id);
        if (len >= 8)  // 协议帧 DLC 固定 8
        {
            parse_channel_chassis(data, msg_id, len, 0);
        }
    }
    thread_proc_sending_can_msg.join();
}

ssize_t CanBoardDriver::SendCanTxMsg(const uint8_t channel, const uint16_t id,
                                     const uint8_t len, const uint8_t* data) {
    (void)channel;
    if (len > CAN_MSG_DATA_MAX_LEN) return -1;
    if (len < 4) return -1;

    // 与 2026-03 车机构建一致：SocketCAN 帧 DLC 固定 8，忽略入参 len
    return m_canbus->Write(data, 8, id);
}


// 反馈帧解析 + 使能状态机
// MainSwitch/Cancel 均为瞬时按钮（2026-10-26 实测：模式由底盘锁存，松开后
// byte5 回 0），因此进入/退出都是事件驱动而非逐帧跟随：
//   进入自动驾驶：BCM1 MainSwitch(0x3AD bit40) 按下（同时证明底盘已激活，
//     未激活前网关屏蔽该位恒 0）；初始即"愿意自动"（take_over=0），发帧由
//     cmd_fresh 看门狗把关（上位机指令 500ms 内有效）。
//   退出自动驾驶（永久，直到再次按下 MainSwitch）：
//   - VCU2 BrakePedalSt(0x3A2)==1（踩制动踏板，协议 5.6）
//   - CDS1(0x3AC) 转向/驾驶/制动/档位任一 TakeOverSt==2(Active)
//     （==1 TempActive 为临时接管——油门接管，由 VCU 自行恢复，不退出）
//   - BCM1 CancelSwitch(0x3AD) 按下
void CanBoardDriver::parse_channel_chassis(unsigned char *data, int p_msgID, int p_len, uint8_t channel)
{
    (void)p_len;
    (void)channel;
    auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    bool publish_now = false;
    static int64_t last_pub_ms = 0;

    switch (p_msgID)
    {
        case drivers::canbus::chassis::Command_VCU1_03A1::ID:  // 0x3A1 方向盘/档位反馈
        {
            static drivers::canbus::chassis::Command_VCU1_03A1 vcu1;
            // 方向盘角度（factor 0.1, offset -600, ±600°）与转速
            m_msg_actuator.epsangle = vcu1.steer_angle(data, 8);
            m_msg_actuator.steerspeed = vcu1.steer_speed(data, 8);
            // ActualGear 0P/1R/2N/3D -> actuator 1P/2R/3N/4D（协议文档 4.6）
            m_msg_actuator.gear = vcu1.actual_gear(data, 8) + 1;
            // EPB 状态：epb_status(bit58-59)。协议文档未记载该信号，但 2026-10-16
            // 实车 candump 证实是固件真实的 EPB 状态：0=释放 / 1=执行中 / 2=锁止，
            // 全程持续上报（切换时经 1 过渡）。勿改用 epb_switch(bit56-57)——那只是
            // 开关按压动作（仅按压瞬间=2），不含锁止状态；与下发侧
            // EPBRequest(0=NoReq/1=Release/2=Lock) 的方向语义也不同。
            m_msg_actuator.epb = vcu1.epb_status(data, 8);
            publish_now = true;
            break;
        }
        case drivers::canbus::chassis::Command_VCU2_03A2::ID:  // 0x3A2 踏板/压力反馈
        {
            static drivers::canbus::chassis::Command_VCU2_03A2 vcu2;
            float escbrakepress = vcu2.master_cylinder_pressure(data, 8);  // bar, 0~200
            m_msg_actuator.escbrakepress = escbrakepress;
            // brakepedal 是 uint8 百分比：满量程 200bar = 100%（2026-10-16 实车实测
            // 踩到 58.6bar，原 /200 写法截断恒 0）
            m_msg_actuator.brakepedal = static_cast<uint8_t>(escbrakepress / 2.0f);

            double pedal = vcu2.acc_pedal_position(data, 8);  // %, 0~100
            m_msg_actuator.gaspedal = static_cast<uint8_t>(pedal);
            m_msg_actuator.gaspedalcar = pedal;

            // 踩制动踏板 => 永久接管（协议 5.6）
            if (vcu2.brake_pedal_status(data, 8) == 1)
            {
                std::lock_guard<std::mutex> lk(m_mutex_take_over_flag);
                m_control_take_over_flag = 1;
            }
            publish_now = true;
            break;
        }
        case drivers::canbus::chassis::Command_ABS1_03A3::ID:  // 0x3A3 车速
        {
            static drivers::canbus::chassis::Command_ABS1_03A3 abs1;
            // VehicleSpeed factor 0.01，单位 km/h（协议 1.3.2），直接输出，不再乘 3.6
            m_msg_actuator.speed = abs1.vehicle_speed(data, 8);
            publish_now = true;
            break;
        }
        case drivers::canbus::chassis::Command_ESC1_03AA::ID:  // 0x3AA 加速度/横摆角速度
        {
            static drivers::canbus::chassis::Command_ESC1_03AA esc1;
            m_msg_actuator.accx = esc1.acceleration_x(data, 8);
            // acc：ESC1 加速度Y轴原始码（raw=(物理值+20)/0.01），与原版二进制对齐
            //（并跑实测原版 2008~2016 ↔ 物理约0.13m/s²）
            m_msg_actuator.acc = static_cast<int32_t>(esc1.acceleration_y(data, 8) * 100.0 + 2000.0);
            m_msg_actuator.yaw = static_cast<int32_t>(esc1.yaw_rate(data, 8));
            break;
        }
        case drivers::canbus::chassis::Command_CDS1_03AC::ID:  // 0x3AC 线控状态/故障/接管
        {
            static drivers::canbus::chassis::Command_CDS1_03AC cds1;
            using AC = drivers::canbus::chassis::Command_CDS1_03AC;

            // 转向+驾驶+制动+档位故障码拼接（沿用旧版 actuator.error 位定义）
            int16_t faultStatus =
                (static_cast<int>(cds1.steering_failure_sts(data, 8)) << 6) +
                (static_cast<int>(cds1.driving_failure_sts(data, 8)) << 4) +
                (static_cast<int>(cds1.braking_failure_sts(data, 8)) << 2) +
                static_cast<int>(cds1.gearing_failure_sts(data, 8));
            m_msg_actuator.error = faultStatus;

            // 线控状态：任一通道 AutoControlSt 非 Inactive，或任一状态机>1（1=待命）
            // （2026-10-16 实测：激活过程状态机走 3/5/6/15，瞬时可能 AutoControlSt 仍为0）
            uint8_t wire = 0;
            wire |= (cds1.steering_auto_control_sts(data, 8) == AC::_steering_auto_control_sts_Active);
            wire |= (cds1.driving_auto_control_sts(data, 8) != AC::_driving_auto_control_sts_Inactive) << 1;
            wire |= (cds1.braking_auto_control_sts(data, 8) == AC::_braking_auto_control_sts_Active) << 2;
            wire |= (cds1.gearing_auto_control_sts(data, 8) == AC::_gearing_auto_control_sts_Active) << 3;
            int sm_max = std::max({cds1.steering_state_machine(data, 8),
                                   cds1.driving_state_machine(data, 8),
                                   cds1.braking_state_machine(data, 8),
                                   cds1.gearing_state_machine(data, 8)});
            m_msg_actuator.wirecontrolstatus = (wire != 0 || sm_max > 1) ? 1 : 0;

            // 任一通道接管状态 Active(2) => 永久接管；TempActive(1) 为临时接管，VCU 自行恢复
            bool permanent_takeover =
                cds1.steering_take_over_sts(data, 8) == AC::_control_takeover_state_Active ||
                cds1.driving_take_over_sts(data, 8) == AC::_control_takeover_state_Active ||
                cds1.braking_take_over_sts(data, 8) == AC::_control_takeover_state_Active ||
                cds1.gearing_take_over_sts(data, 8) == AC::_control_takeover_state_Active;
            if (permanent_takeover)
            {
                std::lock_guard<std::mutex> lk(m_mutex_take_over_flag);
                m_control_take_over_flag = 1;
            }
            publish_now = true;
            break;
        }
        case drivers::canbus::chassis::Command_BCM1_03AD::ID:  // 0x3AD 车身/开关
        {
            static drivers::canbus::chassis::Command_BCM1_03AD bcm1;
            using BC = drivers::canbus::chassis::Command_BCM1_03AD;

            m_msg_actuator.turnlight = bcm1.steering_light_sts(data, 8);   // 0 Off/1 Left/2 Right
            m_msg_actuator.blinkerstatus = bcm1.hazard_light_sts(data, 8); // 0 Off/1 On

            // lights：BCM1 大灯状态位掩码 bit0近光/bit1远光/bit2示宽
            // （转向灯/双闪已由 turnlight/blinkerstatus 单独上报，不并入本字段）
            uint8_t beam_lights = 0;
            beam_lights |= (bcm1.low_beam_sts(data, 8) == BC::_light_sts_On) ? 0x01 : 0;
            beam_lights |= (bcm1.high_beam_sts(data, 8) == BC::_light_sts_On) ? 0x02 : 0;
            beam_lights |= (bcm1.position_light_sts(data, 8) == BC::_light_sts_On) ? 0x04 : 0;
            m_msg_actuator.lights = beam_lights;

            // door：bit0=主驾门开，bit1=机盖开（DBC 仅装载这两个门状态位，
            // 其余门位在 EQM5CO_20260115 DBC 中未定义，实测恒 0，不读）
            uint8_t door_st = 0;
            door_st |= (bcm1.driver_door_sts(data, 8) == BC::_door_state_Open) ? 0x01 : 0;
            door_st |= (bcm1.engine_hood_sts(data, 8) == BC::_door_state_Open) ? 0x02 : 0;
            m_msg_actuator.door = door_st;

            // MainSwitch/CancelSwitch 均为瞬时按钮（2026-10-26 线控激活态实测：
            // 模式由底盘锁存，松开后 byte5 回 0，不能把"松开"当退出）。
            //   MainSwitch 按下 = 进入/恢复自动（同时证明底盘已激活）
            //   Cancel   按下 = 请求退出；踩刹车 / CDS1 接管 = 强制退出（见各自 case）
            // 激活前 MainSwitch 恒 0（网关屏蔽），进入只看 cmd_fresh —— 自举
            BC::SwitchState ms = bcm1.main_switch(data, 8);
            BC::SwitchState cancel = bcm1.cancel_switch(data, 8);
            {
                std::lock_guard<std::mutex> lk(m_mutex_take_over_flag);
                if (ms == BC::_switch_sts_Active)
                {
                    m_mainswitch_ever_active = true;
                    m_control_take_over_flag = 0;
                }
                if (cancel == BC::_switch_sts_Active)
                {
                    m_control_take_over_flag = 1;
                }
            }
            publish_now = true;
            break;
        }
        case drivers::canbus::chassis::Command_GW1_03AE::ID:  // 0x3AE 里程/电量
        {
            static drivers::canbus::chassis::Command_GW1_03AE gw1;
            m_msg_actuator.mil = static_cast<int32_t>(gw1.odometer_value(data, 8));  // km
            // 实车为纯电车：协议按燃油车写的 GW1_FuelValue(油量 L)实为 SOC%
            //（2026-10-16 实车核对：byte1=41 时仪表显示电量 41%）
            m_msg_actuator.soc = static_cast<float>(gw1.fuel_value(data, 8));
            break;
        }
        default:
            break;
    }

    // 10Hz 限频发布（协议文档 4.6：/actuator 10Hz）
    if (publish_now)
    {
        int64_t now_ms = static_cast<int64_t>(clock->now().seconds() * 1000);
        if (now_ms - last_pub_ms >= ACTUATOR_PUB_PERIOD_MS)
        {
            last_pub_ms = now_ms;
            m_msg_actuator.isvalid = 1;
            m_msg_actuator.timestamp = now_ms;
            // sysstatus：0 人工 / 1 自动（协议文档 4.6）
            {
                std::lock_guard<std::mutex> lk(m_mutex_take_over_flag);
                m_msg_actuator.sysstatus = (m_control_take_over_flag == 0) ? 1 : 0;
            }
            pub_actuator->publish(m_msg_actuator);
        }
    }
}

void CanBoardDriver::CbControllon(const common_msgs_humble::msg::Controllon::SharedPtr msg)
{
    auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    m_msg_controllon = *msg;
    m_msg_controllon.timestamp = clock->now().seconds()*1000;
}
void CanBoardDriver::CbControllat(const common_msgs_humble::msg::Controllat::SharedPtr msg)
{
    auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    m_msg_controllat = *msg;
    m_msg_controllat.timestamp = clock->now().seconds()*1000;
}

void CanBoardDriver::ProcSendingCanMsg()
{
    // 控制帧周期 10ms（协议 1.3.1：Cycle Time 10ms）
    rclcpp::Rate loop(100);
    drivers::canbus::chassis::Command_ACU1_0301 acu1;
    drivers::canbus::chassis::Command_ACU2_0302 acu2;
    drivers::canbus::chassis::Command_ACU3_0303 acu3;
    uint8_t buff[drivers::canbus::chassis::CAN_DATA_LENGTH] = {0};
    auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    uint32_t counter = 0;
    int take_over;

    // rx_only 时仅旁听：不向总线发送任何控制帧
    auto tx = [this](uint16_t id, const uint8_t* data) {
        if (!m_rx_only)
        {
            SendCanTxMsg(0, id, drivers::canbus::chassis::CAN_DATA_LENGTH, data);
        }
    };

/*
线控进入顺序（协议 5.5）：松手闸 + 档位 N/D + 按下 BCM1 MainSwitch（车内银钮/拨杆动作）。
MainSwitch/Cancel 为瞬时按钮、模式由底盘锁存：take_over=0（自动）期间持续发帧，
退出途径见 parse_channel_chassis 注释（踩刹车/CDS1 接管/Cancel）。
发送侧油门最后生效：有制动请求时油门清零（沿用旧版策略）。
*/
    while (rclcpp::ok())
    {
        {
            std::lock_guard<std::mutex> lk(m_mutex_take_over_flag);
            take_over = m_control_take_over_flag;
        }

        uint64_t now = clock->now().seconds()*1000;
        bool cmd_fresh = (now - m_msg_controllat.timestamp < CMD_FRESH_MS)
                      && (now - m_msg_controllon.timestamp < CMD_FRESH_MS)
                      && (m_msg_controllon.isvalid != 0)
                      && (m_msg_controllat.isvalid != 0);

        if (take_over == 0 && cmd_fresh)  // auto mode with valid commands
        {
            // ---- ACU1 0x301 纵向/档位/EPB ----
            // 制动：controllon.brakepedal(%) → 请求压力 = 0.1*brakepedal (MPa，满量程 10MPa)
            //   编码器按 负 MPa 输入 /-0.01 写 bit38（详见 command_0301.cpp）
            double brake = -0.1 * m_msg_controllon.brakepedal;
            int torque = m_msg_controllon.gaspedal;
            if (brake < 0)
            {
                torque = 0;  // 制动优先，切断油门
            }

            drivers::canbus::chassis::Command_ACU1_0301::DriveCtlState drive_st =
                drivers::canbus::chassis::Command_ACU1_0301::drive_control_state_Throttle_Request;  // PDF: 2 Throttle Request
            drivers::canbus::chassis::Command_ACU1_0301::BrakeCtrlState brake_st =
                (brake < 0)
                ? drivers::canbus::chassis::Command_ACU1_0301::brake_control_state_Pressure_Request  // PDF: 2 Pressure Request
                : drivers::canbus::chassis::Command_ACU1_0301::brake_control_state_No_Request;
            drivers::canbus::chassis::Command_ACU1_0301::GearCtrlState gear_st =
                drivers::canbus::chassis::Command_ACU1_0301::gear_control_state_Request;

            // controllon.gear 1P/2R/3N/4D -> GearingRequest 0P/1R/2N/3D
            int gear_req = m_msg_controllon.gear - 1;
            if (gear_req < 0) gear_req = 0;
            if (gear_req > 3) gear_req = 3;
            int epb_req = m_msg_controllon.epb;  // 0 No / 1 Release / 2 Lock
            if (epb_req < 0) epb_req = 0;
            if (epb_req > 3) epb_req = 3;

            // control_mode==2 横向标定：纵向全部 No_Request
            if (m_control_mode == 2)
            {
                drive_st = drivers::canbus::chassis::Command_ACU1_0301::drive_control_state_No_Request;
                brake_st = drivers::canbus::chassis::Command_ACU1_0301::brake_control_state_No_Request;
                gear_st = drivers::canbus::chassis::Command_ACU1_0301::gear_control_state_No_Request;
            }

            acu1.drive_control_state(drive_st)
                ->brake_control_state(brake_st)
                ->gear_control_state(gear_st)
                ->gear_request(static_cast<drivers::canbus::chassis::Command_ACU1_0301::GearRequest>(gear_req))
                ->epb_request(static_cast<drivers::canbus::chassis::Command_ACU1_0301::EPB_Request>(epb_req))
                ->drive_throttle_request(torque)
                ->brake_deceleration_request(brake)
                ->live_counter(counter);
            acu1.UpdateData(buff);
            tx(drivers::canbus::chassis::Command_ACU1_0301::ID, buff);

            // ---- ACU2 0x302 转向 ----
            if (m_control_mode != 1)  // 非"纵向标定"时控转向
            {
                // epstorque<=0（上位机未给）时用默认 200°/s，避免 EPS 不响应
                int steer_speed = (m_msg_controllat.epstorque > 0) ? m_msg_controllat.epstorque : 200;
                acu2.steering_control_state(
                        drivers::canbus::chassis::Command_ACU2_0302::_steering_control_state_Request)
                    ->steering_speed_request(steer_speed)
                    ->steering_angle_request(m_msg_controllat.epsangle)
                    ->live_counter(counter);
            }
            else
            {
                acu2.steering_control_state(
                        drivers::canbus::chassis::Command_ACU2_0302::_steering_control_state_No_Request)
                    ->live_counter(counter);
            }
            acu2.UpdateData(buff);
            tx(drivers::canbus::chassis::Command_ACU2_0302::ID, buff);

            // ---- ACU3 0x303 灯光 ----
            // controllat.lights：0 Off / 1 左转 / 2 右转
            // ponytail: 协议 ACU3 只定义 bit8转向灯/bit10大灯/bit16前雨刮，
            // 没有"双闪/喇叭/后雨刮"位。原代码往保留位 bit12/13/18 写值（双闪会被真的置1），
            // 底盘可能因此丢整帧 → 灯光全失效。厂商确认 bit12 含义后再加回。
            drivers::canbus::chassis::Command_ACU3_0303::SteerLampRequest steer_lamp =
                drivers::canbus::chassis::Command_ACU3_0303::__steering_lamp_request_Off;
            if (m_msg_controllat.lights == 1)
            {
                steer_lamp = drivers::canbus::chassis::Command_ACU3_0303::__steering_lamp_request_Left_On;
            }
            else if (m_msg_controllat.lights == 2)
            {
                steer_lamp = drivers::canbus::chassis::Command_ACU3_0303::__steering_lamp_request_Right_On;
            }
            acu3.steering_lamp_request(steer_lamp)
                ->live_counter(counter);
            acu3.UpdateData(buff);
            tx(drivers::canbus::chassis::Command_ACU3_0303::ID, buff);
        }
        else  // 手动模式或指令失效：全部 No_Request 释放执行器
        {
            acu1.drive_control_state(drivers::canbus::chassis::Command_ACU1_0301::drive_control_state_No_Request)
                ->brake_control_state(drivers::canbus::chassis::Command_ACU1_0301::brake_control_state_No_Request)
                ->gear_control_state(drivers::canbus::chassis::Command_ACU1_0301::gear_control_state_No_Request)
                ->epb_request(drivers::canbus::chassis::Command_ACU1_0301::epb_request_No_Request)
                ->live_counter(counter);
            acu1.UpdateData(buff);
            tx(drivers::canbus::chassis::Command_ACU1_0301::ID, buff);

            acu2.steering_control_state(
                    drivers::canbus::chassis::Command_ACU2_0302::_steering_control_state_No_Request)
                ->live_counter(counter);
            acu2.UpdateData(buff);
            tx(drivers::canbus::chassis::Command_ACU2_0302::ID, buff);

            acu3.steering_lamp_request(drivers::canbus::chassis::Command_ACU3_0303::__steering_lamp_request_Off)
                ->live_counter(counter);
            acu3.UpdateData(buff);
            tx(drivers::canbus::chassis::Command_ACU3_0303::ID, buff);
        }

        acu1.Reset();
        acu2.Reset();
        acu3.Reset();
        counter = (counter + 1) & 0x0F;
        loop.sleep();
    }
}

