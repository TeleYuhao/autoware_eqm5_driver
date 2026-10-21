#include "eqm5_ars408/ros_wrapper/ars408_node.hpp"

#include <linux/can.h>
#include <poll.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "eqm5_ars408/hw_interface/transport.hpp"
#include "eqm5_ars408/radar_objects_conversion.hpp"

namespace eqm5_ars408
{

Ars408Node::Ars408Node(const rclcpp::NodeOptions & options) : Node("ars408", options)
{
  const std::string interface = declare_parameter<std::string>("interface", "can1");
  const int id_base = static_cast<int>(declare_parameter<int>("id_base", 0x600));
  frame_id_ = declare_parameter<std::string>("frame_id", "radar_front_link");
  if (id_base != 0x600 && id_base != 0x610) {
    RCLCPP_FATAL(get_logger(), "id_base 只支持 0x600 / 0x610，收到 0x%X", id_base);
    throw std::runtime_error("eqm5_ars408: invalid id_base");
  }
  decoder_ = Ars408Decoder(static_cast<std::uint32_t>(id_base));

  pub_ = create_publisher<radar_msgs_humble::msg::Sensorradar>("~/sensorradar", 10);
  objects_pub_ =
    create_publisher<autoware_sensing_msgs::msg::RadarObjects>("~/radar_objects", 10);
  // radar_info 一次性发布（transient_local，晚启动的订阅方也能拿到）
  info_pub_ = create_publisher<autoware_sensing_msgs::msg::RadarInfo>(
    "~/radar_info", rclcpp::QoS(1).transient_local());
  {
    autoware_sensing_msgs::msg::RadarInfo info;
    info.header.stamp = now();
    info.header.frame_id = frame_id_;
    info.absolute_dynamics = false;  // ARS408 输出相对动力学
    for (const uint32_t c : {0u, 1u, 2u, 5u, 6u, 7u}) {  // UNKNOWN/CAR/TRUCK/MOTO/BIKE/PED
      info.available_classes.push_back(c);
    }
    info_pub_->publish(info);
  }

  const std::vector<std::uint32_t> accept_ids{
    static_cast<std::uint32_t>(id_base) + 0x0A, static_cast<std::uint32_t>(id_base) + 0x0B,
    static_cast<std::uint32_t>(id_base) + 0x0C, static_cast<std::uint32_t>(id_base) + 0x0D,
    static_cast<std::uint32_t>(id_base) + 0x0E};
  std::string error;
  transport_ = open_transport(interface, accept_ids, error);
  if (!transport_) {
    RCLCPP_FATAL(get_logger(), "%s（interface=%s）", error.c_str(), interface.c_str());
    throw std::runtime_error("eqm5_ars408: " + error);
  }
  RCLCPP_INFO(get_logger(), "ars408 启动：transport=%s id_base=0x%03X（0x%03X-0x%03X）",
              transport_->name().c_str(), id_base, id_base + 0xA, id_base + 0xE);

  thread_ = std::thread([this] { spin_can(); });
}

Ars408Node::~Ars408Node()
{
  stop_.store(true);
  if (thread_.joinable()) {
    thread_.join();
  }
}

void Ars408Node::spin_can()
{
  while (!stop_.load() && rclcpp::ok()) {
    struct pollfd pfd;
    pfd.fd = transport_->fd();
    pfd.events = POLLIN;
    pfd.revents = 0;
    const int pr = ::poll(&pfd, 1, 200);
    if (pr < 0) {
      if (errno == EINTR) {
        continue;
      }
      RCLCPP_ERROR(get_logger(), "poll() 失败: %s", std::strerror(errno));
      break;
    }
    if (pr > 0 && (pfd.revents & POLLIN) != 0) {
      struct can_frame frame;
      while (transport_->read_frame(frame, 0)) {
        rx_frames_.fetch_add(1);
        if (decoder_.decode(frame.can_id & CAN_SFF_MASK, frame.data)) {
          publish_cycle();
        }
      }
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                         "ARS408: 收帧 %llu，周期 %llu，累计目标 %llu",  // NOLINT
                         static_cast<unsigned long long>(rx_frames_.load()),
                         static_cast<unsigned long long>(cycles_.load()),
                         static_cast<unsigned long long>(objects_total_.load()));
  }
}

// 原厂 PubMsg（radardriver.cpp:245-290）字段逐一对应；x/y 互换照抄原厂。
// 同一快照同时发 autoware RadarObjects（轴向交换/枚举映射见 radar_objects_conversion.hpp）。
void Ars408Node::publish_cycle()
{
  radar_msgs_humble::msg::Sensorradar msg;
  msg.isvalid = 1;
  autoware_sensing_msgs::msg::RadarObjects objects;
  objects.header.stamp = now();  // Sensorradar 无 header，用周期快照发布时刻
  objects.header.frame_id = frame_id_;
  for (const auto & o : decoder_.objects()) {
    if (!o.is_update) {
      continue;
    }
    radar_msgs_humble::msg::Radarobject ob;
    float x = o.lateral_dist;
    const float y = o.longitude_dist;
    if (std::fabs(x) < 0.0001F) {
      x = 0.F;  // 原厂：横向距离近零时归零
    }
    ob.id = o.obstacle_id;
    ob.x = x;
    ob.y = y;
    ob.relspeedy = o.longitude_vel;
    ob.relspeedx = o.lateral_vel;
    ob.length = o.length;
    ob.width = o.width;
    ob.classification = o.obstacle_class;
    ob.flag = 0;  // 原厂恒 0（which radar），多雷达融合时由下游标记
    ob.distlat_rms = o.dis_lat_rms;
    ob.distlong_rms = o.dis_long_rms;
    ob.vrellong_rms = o.vrel_long_rms;
    ob.vrellat_rms = o.vrel_lat_rms;
    ob.arellong_rms = o.are_long_rms;
    ob.arellat_rms = o.are_lat_rms;
    ob.orientation_rms = o.orientation_angle_rms;
    ob.dyn_prop = o.dyn_prop;
    ob.rcs = o.rcs;
    ob.meas_state = o.meas_state;
    ob.prob_of_exist = o.prob_of_exist;
    ob.arel_long = o.are_long;
    ob.arel_lat = o.are_lat;
    ob.orientation_angel = o.orientation_angle;
    ob.colldetregionbitfield = o.coll_det_region_bitfield;
    msg.obs.push_back(ob);

    // ---- RadarObjects（同一目标的 ROS 惯例表达）----
    RadarTargetIn in;
    in.id = o.obstacle_id;
    in.lon = o.longitude_dist;
    in.lat = o.lateral_dist;
    in.vlon = o.longitude_vel;
    in.vlat = o.lateral_vel;
    in.alon = o.are_long;
    in.alat = o.are_lat;
    in.length = o.length;
    in.width = o.width;
    in.ori_deg = o.orientation_angle;
    in.cls = o.obstacle_class;
    in.dyn_prop = o.dyn_prop;
    in.meas_state = o.meas_state;
    in.prob_of_exist = o.prob_of_exist;
    in.rms_dlong = o.dis_long_rms;
    in.rms_dlat = o.dis_lat_rms;
    in.rms_vlong = o.vrel_long_rms;
    in.rms_vlat = o.vrel_lat_rms;
    in.rms_along = o.are_long_rms;
    in.rms_alat = o.are_lat_rms;
    in.rms_ori = o.orientation_angle_rms;

    const auto t = convert_radar_target(in);
    autoware_sensing_msgs::msg::RadarObject ro;
    ro.object_id = t.object_id;
    ro.measurement_status = t.measurement_status;
    ro.movement_status = t.movement_status;
    ro.position.x = t.x;
    ro.position.y = t.y;
    ro.velocity.x = t.vx;
    ro.velocity.y = t.vy;
    ro.acceleration.x = t.ax;
    ro.acceleration.y = t.ay;
    ro.size.x = t.size_x;
    ro.size.y = t.size_y;  // z 留 0，由下游 adapter 默认值补
    ro.position_covariance[0] = t.var_x;   // 6 元上三角只填对角
    ro.position_covariance[3] = t.var_y;
    ro.velocity_covariance[0] = t.var_vx;
    ro.velocity_covariance[3] = t.var_vy;
    ro.acceleration_covariance[0] = t.var_ax;
    ro.acceleration_covariance[3] = t.var_ay;
    for (auto & v : ro.size_covariance) {
      v = autoware_sensing_msgs::msg::RadarObject::INVALID_COV_VALUE;  // 协议无尺寸 rms
    }
    ro.orientation = t.orientation;
    ro.orientation_std = t.orientation_std;
    ro.existence_probability = t.existence_probability;
    autoware_sensing_msgs::msg::RadarClassification rc;
    rc.label = t.classification_label;
    rc.probability = t.existence_probability;  // ARS408 无分类置信度，用存在概率
    ro.classifications.push_back(rc);
    objects.objects.push_back(ro);
  }
  pub_->publish(msg);
  objects_pub_->publish(objects);
  cycles_.fetch_add(1);
  objects_total_.fetch_add(msg.obs.size());
  decoder_.clear_update_flags();
}

}  // namespace eqm5_ars408
