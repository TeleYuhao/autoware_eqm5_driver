// EQM5 (吉ADZ7223) vehicle interface adapter.
//
// Bridges Autoware's standard vehicle interface contract with Wanji's
// CAN-board driver protocol (common_msgs_humble):
//
//   Autoware -> CAN board:
//     /control/command/control_cmd       (autoware_control_msgs/Control)
//       -> controllon  (longitudinal: brake/gas pedal %)
//       -> controllat  (lateral: steering wheel angle)
//     /control/command/gear_cmd          (autoware_vehicle_msgs/GearCommand)
//       -> merged into controllon.gear
//     /control/command/turn_indicators_cmd / hazard_lights_cmd
//       -> merged into controllat.lights (0 Off/1 Left/2 Right/3 Hazard)
//     /control/command/emergency_cmd     (autoware_control_msgs/Control)
//       -> full braking (brakepedal 100%) with priority
//
//   CAN board -> Autoware:
//     actuator (common_msgs_humble/Actuator)
//       -> /vehicle/status/velocity_status  (autoware_vehicle_msgs/VelocityReport)
//          NOTE actuator.speed is km/h (driver multiplies by 3.6) -> /3.6 back
//       -> /vehicle/status/steering_status (autoware_vehicle_msgs/SteeringReport)
//          epsangle [deg], sign convention verified on vehicle
//       -> /vehicle/status/gear_status    (autoware_vehicle_msgs/GearReport)
//
//   Engage control loop (ADR-0003, M3 前置):
//     /control/control_mode_request      (autoware_vehicle_msgs/srv/ControlModeCommand)
//       服务端=本节点。operation_mode_transition_manager 是客户端（universe
//       node.cpp:27），engage 时发 AUTONOMOUS、退出发 MANUAL，等 success 响应
//     -> /vehicle/status/control_mode    (autoware_vehicle_msgs/ControlModeReport)
//       10Hz 心跳回报当前模式，transition manager 以此判 engage 完成
//
// Engage safety: if no control_cmd within ctrl_timeout_sec, controllon/at
// are published with zero commands and isvalid=0 (board falls back).
//
// TODO(on vehicle): verify steering sign, gear enum mapping, emergency
// behavior with the actual CAN board firmware.

#include <algorithm>
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_command.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_report.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/srv/control_mode_command.hpp>

#include <common_msgs_humble/msg/actuator.hpp>
#include <common_msgs_humble/msg/controllat.hpp>
#include <common_msgs_humble/msg/controllon.hpp>

namespace eqm5_vehicle_interface
{

using Control = autoware_control_msgs::msg::Control;
using GearCommand = autoware_vehicle_msgs::msg::GearCommand;
using GearReport = autoware_vehicle_msgs::msg::GearReport;
using SteeringReport = autoware_vehicle_msgs::msg::SteeringReport;
using VelocityReport = autoware_vehicle_msgs::msg::VelocityReport;
using TurnIndicatorsCommand = autoware_vehicle_msgs::msg::TurnIndicatorsCommand;
using TurnIndicatorsReport = autoware_vehicle_msgs::msg::TurnIndicatorsReport;
using HazardLightsCommand = autoware_vehicle_msgs::msg::HazardLightsCommand;
using HazardLightsReport = autoware_vehicle_msgs::msg::HazardLightsReport;
using ControlModeReport = autoware_vehicle_msgs::msg::ControlModeReport;
using ControlModeCommand = autoware_vehicle_msgs::srv::ControlModeCommand;
using Actuator = common_msgs_humble::msg::Actuator;
using Controllon = common_msgs_humble::msg::Controllon;
using Controllat = common_msgs_humble::msg::Controllat;

class VehicleInterface : public rclcpp::Node
{
public:
  explicit VehicleInterface(const rclcpp::NodeOptions & options)
  : Node("eqm5_vehicle_interface", options)
  {
    // ---- parameters ----
    ctrl_timeout_sec_ = declare_parameter<double>("ctrl_timeout_sec", 0.5);
    steering_sign_ = declare_parameter<double>("steering_sign", -1.0);
    max_steer_wheel_deg_ = declare_parameter<double>("max_steer_wheel_deg", 470.0);
    max_steer_tire_deg_ = declare_parameter<double>("max_steer_tire_deg", 40.0);
    // longitudinal mapping: Autoware Control gives longitudinal.accel [m/s^2];
    // CAN board takes pedal percentage. Map +-max_pedal_accel_ to 0..100%.
    max_pedal_accel_ = declare_parameter<double>("max_pedal_accel_mps2", 2.5);
    brake_bias_ = declare_parameter<double>("brake_bias", 1.0);
    // engage 链闭环后的指令门：true 时 control_cmd/emergency_cmd 仅在
    // control_mode==AUTONOMOUS 时转发。默认 false 保持既有行为（底盘按钮
    // 锁存模式 + 指令新鲜即发），待上车验证 engage 全链后再打开。
    gate_control_by_mode_ = declare_parameter<bool>("gate_control_by_mode", false);

    // 状态话题必须 reliable: Autoware 下游(vehicle_velocity_converter/
    // topic_state_monitor 等)以 RELIABLE 订阅, best_effort 会被 DDS 拒配对,
    // 反馈全断(2026-11-03 实车实测)。sensor_qos 只适合订阅 CAN 板反馈流。
    auto status_qos = rclcpp::QoS(10).reliable();
    auto sensor_qos = rclcpp::QoS(10).best_effort();
    auto cmd_qos = rclcpp::QoS(10).reliable();

    // ---- Autoware status outputs ----
    pub_velocity_ = create_publisher<VelocityReport>(
      "/vehicle/status/velocity_status", status_qos);
    pub_steering_ = create_publisher<SteeringReport>(
      "/vehicle/status/steering_status", status_qos);
    pub_gear_ = create_publisher<GearReport>(
      "/vehicle/status/gear_status", status_qos);
    pub_turn_ = create_publisher<TurnIndicatorsReport>(
      "/vehicle/status/turn_indicators_status", status_qos);
    pub_hazard_ = create_publisher<HazardLightsReport>(
      "/vehicle/status/hazard_lights_status", status_qos);
    pub_control_mode_ = create_publisher<ControlModeReport>(
      "/vehicle/status/control_mode", status_qos);

    // ---- engage: 模式切换服务端（operation_mode_transition_manager 是客户端，
    // universe node.cpp:27；tier4_control_launch 已把服务重映射到 /control/...）----
    srv_control_mode_ = create_service<ControlModeCommand>(
      "/control/control_mode_request",
      [this](
        const std::shared_ptr<rmw_request_id_t>,
        const std::shared_ptr<ControlModeCommand::Request> request,
        std::shared_ptr<ControlModeCommand::Response> response) {
        on_control_mode_request(request, response);
      });

    // ---- CAN board command outputs ----
    pub_controllon_ = create_publisher<Controllon>("controllon", 10);
    pub_controllat_ = create_publisher<Controllat>("controllat", 10);

    // ---- Autoware command inputs ----
    sub_control_ = create_subscription<Control>(
      "/control/command/control_cmd", cmd_qos,
      [this](Control::ConstSharedPtr msg) {on_control(msg);});
    sub_emergency_ = create_subscription<Control>(
      "/control/command/emergency_cmd", cmd_qos,
      [this](Control::ConstSharedPtr msg) {on_emergency(msg);});
    sub_gear_ = create_subscription<GearCommand>(
      "/control/command/gear_cmd", cmd_qos,
      [this](GearCommand::ConstSharedPtr msg) {last_gear_cmd_ = msg->command;});
    sub_turn_ = create_subscription<TurnIndicatorsCommand>(
      "/control/command/turn_indicators_cmd", cmd_qos,
      [this](TurnIndicatorsCommand::ConstSharedPtr msg) {
        last_turn_cmd_ = msg->command;
      });
    sub_hazard_ = create_subscription<HazardLightsCommand>(
      "/control/command/hazard_lights_cmd", cmd_qos,
      [this](HazardLightsCommand::ConstSharedPtr msg) {
        last_hazard_cmd_ = msg->command;
      });

    // ---- CAN board status input (best-effort, sensor-style) ----
    sub_actuator_ = create_subscription<Actuator>(
      "actuator", sensor_qos,
      [this](Actuator::ConstSharedPtr msg) {on_actuator(msg);});

    last_ctrl_time_ = now();

    // ---- watchdog: publish zero-command while Autoware silent ----
    watchdog_ = create_wall_timer(
      std::chrono::milliseconds(100), [this] {on_watchdog();});

    RCLCPP_INFO(get_logger(), "eqm5_vehicle_interface ready");
  }

private:
  // ---- engage: mode switch (transition manager 侧发 AUTONOMOUS/MANUAL 两种) ----
  void on_control_mode_request(
    const std::shared_ptr<ControlModeCommand::Request> & request,
    std::shared_ptr<ControlModeCommand::Response> & response)
  {
    switch (request->mode) {
      case ControlModeCommand::Request::AUTONOMOUS:
        control_mode_ = ControlModeReport::AUTONOMOUS;
        response->success = true;
        RCLCPP_INFO(get_logger(), "control mode -> AUTONOMOUS (engage accepted)");
        break;
      case ControlModeCommand::Request::MANUAL:
        control_mode_ = ControlModeReport::MANUAL;
        emergency_active_ = false;
        response->success = true;
        RCLCPP_INFO(get_logger(), "control mode -> MANUAL (disengage accepted)");
        break;
      case ControlModeCommand::Request::NO_COMMAND:
        // 协议语义 "ignore"：不改模式，视为成功（客户端用于无操作探活）
        response->success = true;
        break;
      default:
        // AUTONOMOUS_STEER_ONLY / AUTONOMOUS_VELOCITY_ONLY 未支持（单轴自动
        // 需底盘通道级使能，协议无此粒度）
        response->success = false;
        RCLCPP_WARN(
          get_logger(), "control mode request mode=%u rejected (unsupported)",
          request->mode);
        break;
    }
    publish_control_mode(now());
  }

  void publish_control_mode(const rclcpp::Time & stamp)
  {
    ControlModeReport report;
    report.stamp = stamp;
    report.mode = control_mode_;
    pub_control_mode_->publish(report);
  }

  void on_control(const Control::ConstSharedPtr & msg)
  {
    if (gate_control_by_mode_ && control_mode_ != ControlModeReport::AUTONOMOUS) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "control_cmd dropped: control_mode != AUTONOMOUS (gate_control_by_mode)");
      return;
    }
    last_ctrl_time_ = now();
    emergency_active_ = false;
    publish_lateral(
      msg->lateral.steering_tire_angle,
      msg->lateral.steering_tire_rotation_rate);
    publish_longitudinal(msg->longitudinal.acceleration);
  }

  void on_emergency(const Control::ConstSharedPtr & /*msg*/)
  {
    // 紧急制动不受 gate_control_by_mode 门禁: 安全通道放行方向失败才算失败
    // (制动被丢 = 车停不下来; 误触发紧急制动有安全员/底盘接管兜底)
    last_ctrl_time_ = now();
    emergency_active_ = true;
    // full stop: hold brake
    publish_lateral(0.0, 0.0);
    Controllon lon;
    fill_header(lon);
    lon.isvalid = 1;
    lon.brakemethod = 1;
    lon.brakepedal = 100.0f;
    pub_controllon_->publish(lon);
  }

  void on_actuator(const Actuator::ConstSharedPtr & msg)
  {
    const rclcpp::Time stamp = now();

    // velocity: driver reports km/h -> m/s
    VelocityReport vel;
    vel.header.frame_id = "base_link";
    vel.header.stamp = stamp;
    vel.longitudinal_velocity = msg->speed / 3.6;
    vel.lateral_velocity = 0.0;
    vel.heading_rate = 0.0;  // filled by EKF upstream if needed
    pub_velocity_->publish(vel);

    // steering: CAN board reports steering WHEEL angle (epsangle, deg).
    // SteeringReport carries TIRE angle; convert via wheel/tire ratio.
    const double wheel_deg = steering_sign_ * static_cast<double>(msg->epsangle);
    const double ratio = max_steer_wheel_deg_ / max_steer_tire_deg_;
    SteeringReport steer;
    steer.stamp = stamp;
    steer.steering_tire_angle =
      static_cast<float>(wheel_deg / ratio * M_PI / 180.0);
    pub_steering_->publish(steer);

    // gear
    GearReport gear;
    gear.stamp = stamp;
    gear.report = map_gear(msg->gear);
    pub_gear_->publish(gear);

    // turn indicators: CAN BCM1 0 Off/1 Left/2 Right → DISABLE=1/LEFT=2/RIGHT=3
    TurnIndicatorsReport turn;
    turn.stamp = stamp;
    switch (msg->turnlight) {
      case 1:
        turn.report = TurnIndicatorsReport::ENABLE_LEFT;
        break;
      case 2:
        turn.report = TurnIndicatorsReport::ENABLE_RIGHT;
        break;
      default:
        turn.report = TurnIndicatorsReport::DISABLE;
        break;
    }
    pub_turn_->publish(turn);

    // hazard lights: blinkerstatus 0 Off/1 On → DISABLE=1/ENABLE=2
    HazardLightsReport hz;
    hz.stamp = stamp;
    hz.report = msg->blinkerstatus ? HazardLightsReport::ENABLE : HazardLightsReport::DISABLE;
    pub_hazard_->publish(hz);
  }

  void on_watchdog()
  {
    // ControlModeReport 10Hz 心跳：不依赖 actuator 流（模式是本节点状态，
    // 非底盘数据）；transition manager 依赖它判 engage 完成
    publish_control_mode(now());

    if ((now() - last_ctrl_time_).seconds() > ctrl_timeout_sec_ &&
      rclcpp::ok())
    {
      Controllon lon;
      fill_header(lon);
      lon.isvalid = 0;
      pub_controllon_->publish(lon);
      Controllat lat;
      fill_header(lat);
      lat.isvalid = 0;
      pub_controllat_->publish(lat);
    }
  }

  void publish_lateral(const double steering_tire_angle, const double rate)
  {
    (void)rate;
    // Autoware gives TIRE angle [rad] (left+); CAN board takes WHEEL angle
    // [deg]. Ratio from physical limits (TODO refine with Ackermann test).
    // NOTE: epsangle sign convention on the board is verified on vehicle;
    // steering_sign_ applies to BOTH directions so that
    // status(tire) and command(wheel) are mutually consistent (round-trip).
    const double ratio = max_steer_wheel_deg_ / max_steer_tire_deg_;
    const double wheel_deg =
      steering_sign_ * steering_tire_angle * 180.0 / M_PI * ratio;
    Controllat lat;
    fill_header(lat);
    lat.isvalid = 1;
    lat.epsmethod = 1;
    lat.epsangle = static_cast<int16_t>(
      std::clamp(wheel_deg, -max_steer_wheel_deg_, max_steer_wheel_deg_));
    lat.lights = light_cmd();  // can_board_driver: 0 Off/1 Left/2 Right/3 Hazard
    pub_controllat_->publish(lat);
  }

  void publish_longitudinal(const double accel)
  {
    Controllon lon;
    fill_header(lon);
    lon.isvalid = 1;
    lon.pcmethod = 1;  // enable upper-computer control
    lon.gear = gear_to_can(last_gear_cmd_);
    if (accel >= 0.0) {
      lon.gaspedal = static_cast<float>(
        std::clamp(accel / max_pedal_accel_, 0.0, 1.0) * 100.0);
      lon.brakemethod = 0;
      lon.brakepedal = 0.0f;
    } else {
      lon.gaspedal = 0.0f;
      lon.brakemethod = 1;
      lon.brakepedal = static_cast<float>(
        std::clamp(-accel * brake_bias_ / max_pedal_accel_, 0.0, 1.0) * 100.0);
    }
    pub_controllon_->publish(lon);
  }

  static void fill_header(Controllon & m)
  {
    // timestamp is filled by the driver (ms); keep 0 and let board stamp
    m.timestamp = 0;
  }
  static void fill_header(Controllat & m) {m.timestamp = 0;}

  uint8_t gear_to_can(const uint8_t aw_gear) const
  {
    // autoware_vehicle_msgs GearCommand constants (official):
    //   NONE=0, NEUTRAL=1, DRIVE=2..19, REVERSE=20, PARK=22, LOW=23..
    // CAN board gear encoding: verify on vehicle; initial guess below
    switch (aw_gear) {
      case GearCommand::PARK: return 1;
      case GearCommand::REVERSE: return 2;
      case GearCommand::NEUTRAL: return 3;
      case GearCommand::DRIVE: return 4;
      default: return 3;
    }
  }

  uint8_t map_gear(const uint8_t can_gear) const
  {
    switch (can_gear) {
      case 1: return GearReport::PARK;
      case 2: return GearReport::REVERSE;
      case 3: return GearReport::NEUTRAL;
      case 4: return GearReport::DRIVE;
      default: return GearReport::NEUTRAL;
    }
  }

  uint8_t light_cmd() const
  {
    // can_board_driver / ACU3_0303 convention: 0 Off, 1 Left, 2 Right, 3 Hazard
    if (last_hazard_cmd_ == HazardLightsCommand::ENABLE) return 3;
    if (last_turn_cmd_ == TurnIndicatorsCommand::ENABLE_LEFT) return 1;
    if (last_turn_cmd_ == TurnIndicatorsCommand::ENABLE_RIGHT) return 2;
    return 0;
  }

  // ---- state ----
  double ctrl_timeout_sec_{0.5};
  double steering_sign_{-1.0};
  double max_steer_wheel_deg_{470.0};
  double max_steer_tire_deg_{40.0};  // TODO refine on vehicle (lock-to-lock test)
  double max_pedal_accel_{2.5};
  double brake_bias_{1.0};
  bool emergency_active_{false};
  bool gate_control_by_mode_{false};
  uint8_t control_mode_{ControlModeReport::NOT_READY};

  uint8_t last_gear_cmd_{GearCommand::NEUTRAL};
  uint8_t last_turn_cmd_{0};
  uint8_t last_hazard_cmd_{0};
  rclcpp::Time last_ctrl_time_;

  rclcpp::Publisher<VelocityReport>::SharedPtr pub_velocity_;
  rclcpp::Publisher<SteeringReport>::SharedPtr pub_steering_;
  rclcpp::Publisher<GearReport>::SharedPtr pub_gear_;
  rclcpp::Publisher<TurnIndicatorsReport>::SharedPtr pub_turn_;
  rclcpp::Publisher<HazardLightsReport>::SharedPtr pub_hazard_;
  rclcpp::Publisher<ControlModeReport>::SharedPtr pub_control_mode_;
  rclcpp::Publisher<Controllon>::SharedPtr pub_controllon_;
  rclcpp::Publisher<Controllat>::SharedPtr pub_controllat_;

  rclcpp::Service<ControlModeCommand>::SharedPtr srv_control_mode_;

  rclcpp::Subscription<Control>::SharedPtr sub_control_;
  rclcpp::Subscription<Control>::SharedPtr sub_emergency_;
  rclcpp::Subscription<GearCommand>::SharedPtr sub_gear_;
  rclcpp::Subscription<TurnIndicatorsCommand>::SharedPtr sub_turn_;
  rclcpp::Subscription<HazardLightsCommand>::SharedPtr sub_hazard_;
  rclcpp::Subscription<Actuator>::SharedPtr sub_actuator_;

  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace eqm5_vehicle_interface

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<eqm5_vehicle_interface::VehicleInterface>(
      rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
