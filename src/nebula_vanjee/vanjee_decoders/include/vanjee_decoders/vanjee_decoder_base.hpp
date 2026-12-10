// Copyright 2026 yuhao
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Shared scan-assembly logic for the Vanjee 750 / 760 decoders.
//
// Frame semantics (identical in both vendor decode paths):
//  - a scan closes when `pkt_id == total_pkt_num`
//    (decoder_packet_general_version_base.hpp:272-281,
//     decoder_vanjee_760.hpp:751-757 of the 760 SDK)
//  - an early close happens when `circle_id` advances while points are
//    buffered (decoder_packet_general_version_base.hpp:236-249)
//  - a circle jump > 1 means packet loss: the partial scan is dropped
//    (same lines)
// Per-point timestamps are offsets [ns] relative to the start of the scan
// (Nebula convention for NebulaPoint::time_stamp), matching the vendor's
// `ts_first_point=true, use_offset_timestamp=true` mode that the vehicle
// deployment uses.

#ifndef VANJEE_DECODERS__VANJEE_DECODER_BASE_HPP_
#define VANJEE_DECODERS__VANJEE_DECODER_BASE_HPP_

#include "vanjee_decoders/vanjee_packet.hpp"
#include "vanjee_decoders/vanjee_scan_decoder.hpp"

#include <nebula_core_common/point_types.hpp>
#include <nebula_core_common/util/stopwatch.hpp>
#include <vanjee_common/vanjee_common.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace nebula::drivers
{

class VanjeeDecoderBase : public VanjeeScanDecoder
{
public:
  void set_pointcloud_callback(pointcloud_callback_t callback) override
  {
    pointcloud_callback_ = std::move(callback);
  }

  VanjeePacketDecodeResult unpack(
    const std::vector<uint8_t> & packet, uint64_t receive_time_ns) override
  {
    const bool measure_timing = config_ && config_->enable_debug_timing;
    std::optional<util::Stopwatch> decode_watch;
    if (measure_timing) {
      decode_watch.emplace();
    }
    const auto elapsed = [&decode_watch]() -> uint64_t {
      return decode_watch ? decode_watch->elapsed_ns() : 0ULL;
    };
    callback_time_ns_ = 0;
    did_scan_complete_ = false;

    const auto kind = vanjee_packet::classify(packet.data(), packet.size());
    if (kind == vanjee_packet::PacketKind::DIFOP) {
      return finish(elapsed(), VanjeeDecodeError::NOT_MSOP);
    }
    if (kind == vanjee_packet::PacketKind::UNKNOWN) {
      return finish(elapsed(), VanjeeDecodeError::NOT_MSOP);
    }
    if (!accepts(kind)) {
      return finish(elapsed(), VanjeeDecodeError::NOT_MSOP);
    }
    if (!vanjee_packet::validate_tail_and_checksum(packet.data(), packet.size())) {
      return finish(elapsed(), VanjeeDecodeError::PACKET_PARSE_FAILED);
    }

    const auto header = vanjee_packet::parse_header(packet.data());

    // Packet loss / scan bookkeeping, vendor semantics.
    const uint32_t circle_delta =
      (header.circle_id + 0x10000u - previous_circle_id_) % 0x10000u;
    const bool circle_advanced = circle_delta == 1;
    previous_circle_id_ = header.circle_id;

    if (circle_delta > 1) {
      reset_scan();
    } else if (circle_advanced && scan_started_ && !frames_[active_frame_]->empty()) {
      // circle rolled over to a new revolution before pkt_id reached
      // total_pkt_num: publish what we have (vendor early split).
      close_scan();
    }

    if (header.pkt_id == 1 && scan_started_ && !frames_[active_frame_]->empty()) {
      // Defensive: a new frame started while the previous one never closed.
      close_scan();
    }

    if (!scan_started_) {
      scan_timestamp_ns_ = select_timestamp(header, receive_time_ns);
      // 票 07 票外加固:留存 select_timestamp() 返回值供 metadata 带出
      // (close_scan 会清 scan_timestamp_ns_,本成员不清,逐包可取)。
      selected_scan_timestamp_ns_ = scan_timestamp_ns_;
      scan_started_ = true;
    }

    if (!decode_blocks(packet, kind, header)) {
      reset_scan();
      return finish(elapsed(), VanjeeDecodeError::CALIBRATION_MISSING);
    }

    if (header.pkt_id == header.total_pkt_num && scan_started_) {
      close_scan();
    }

    VanjeePacketMetadata metadata;
    metadata.packet_timestamp_ns = header.timestamp_ns;
    metadata.did_scan_complete = did_scan_complete_;
    metadata.clock_source = header.clock_source;  // 票 07 B4:失锁可见性带出 wrapper
    metadata.selected_scan_timestamp_ns = selected_scan_timestamp_ns_;  // 票外加固:合理性门取值
    return finish(elapsed(), std::move(metadata));
  }

protected:
  explicit VanjeeDecoderBase(const std::shared_ptr<const VanjeeSensorConfiguration> & config)
  : config_(config)
  {
    for (auto & frame : frames_) {
      frame = std::make_shared<NebulaPointCloud>();
      frame->reserve(200'000);
    }
  }

  /// @brief Whether this decoder handles the classified packet kind.
  virtual bool accepts(vanjee_packet::PacketKind kind) const = 0;

  /// @brief Decode all data blocks of the packet into `frame_`.
  /// @return false on fatal decode problems (e.g. missing calibration).
  virtual bool decode_blocks(
    const std::vector<uint8_t> & packet, vanjee_packet::PacketKind kind,
    const vanjee_packet::PacketHeader & header) = 0;

  /// Range gate applied to every point (vendor distance_section_.in()).
  bool distance_in_range(float distance) const
  {
    return config_->min_range <= distance && distance <= config_->max_range;
  }

  /// Echo gate: DUAL publishes both echoes, everything else the first only
  /// (vendor `publish_mode` 0/2 semantics).
  bool echo_published(uint8_t echo) const
  {
    return config_->return_mode == ReturnMode::DUAL || echo == 1;
  }

  /// Azimuth window [deg] on the FINAL azimuth, default full circle.
  /// `mirrored`: the 760 vendor export filters on (360000 - az) mdeg
  /// (decoder_vanjee_760.hpp:557 of the 760 SDK); the 750 filters directly.
  bool azimuth_published(uint32_t azimuth_mdeg, bool mirrored) const
  {
    const double min_deg = config_->azimuth_min_deg;
    const double max_deg = config_->azimuth_max_deg;
    if (min_deg == 0.0 && max_deg >= 360.0) return true;

    uint32_t mask = azimuth_mdeg;
    if (mirrored) {
      mask = (360000u - azimuth_mdeg) % 360000u;
    }
    const uint32_t min_mdeg = static_cast<uint32_t>(min_deg * 1000.0);
    const uint32_t max_mdeg = static_cast<uint32_t>(max_deg * 1000.0);
    if (min_mdeg < max_mdeg) {
      return !(mask < min_mdeg || mask > max_mdeg);
    }
    return !(mask > max_mdeg && mask < min_mdeg);
  }

  /// Select the scan base timestamp: sensor time or host receive time.
  /// 票 07 B2:换算只在此单点执行(方案文档 §3 唯一转换边界),逐点相对
  /// 时戳 time_offset_ns 不参与。false 分支保持现状(主机收包戳)。
  uint64_t select_timestamp(
    const vanjee_packet::PacketHeader & header, uint64_t receive_time_ns) const
  {
    if (config_->use_sensor_time) {
      const int64_t offset_ns = static_cast<int64_t>(config_->timestamp_offset_sec * 1e9);
      const int64_t sensor_ns = static_cast<int64_t>(header.timestamp_ns) + offset_ns;
      if (sensor_ns <= 0) {
        // 防御性:offset 合理时仅 |offset|>58 年才可能翻转;实际触发说明包内
        // 时戳缺失(=0)却开了换算——fail-visible,不静默吞掉,回退原始包内时戳。
        const auto now = std::chrono::steady_clock::now();
        if (now - last_stamp_scale_error_time_ > std::chrono::seconds(5)) {
          last_stamp_scale_error_time_ = now;
          // 解码库无 ROS 依赖,ERROR 走 stderr(launch 日志可见),5s 节流。
          std::fprintf(
            stderr,
            "vanjee_decoder [ERROR]: timestamp_offset_sec made the sensor stamp "
            "non-positive (%lld ns from packet %llu ns); returning the raw packet "
            "timestamp - check clock_source and timestamp_offset_sec config\n",
            static_cast<long long>(sensor_ns),
            static_cast<unsigned long long>(header.timestamp_ns));
        }
        return header.timestamp_ns;
      }
      return static_cast<uint64_t>(sensor_ns);
    }
    return receive_time_ns;
  }

  /// Build a NebulaPoint from spherical components. Azimuth/elevation are
  /// absolute angles in the ROS sensor frame (x forward, y left, z up).
  static NebulaPoint make_point(
    float distance, float azimuth_rad, float elevation_rad, uint8_t intensity,
    uint16_t ring, uint8_t echo, uint32_t time_offset_ns)
  {
    NebulaPoint point;
    const float xy_distance = distance * std::cos(elevation_rad);
    point.x = xy_distance * std::cos(azimuth_rad);
    point.y = xy_distance * std::sin(azimuth_rad);
    point.z = distance * std::sin(elevation_rad);
    point.intensity = intensity;
    point.channel = ring;
    point.azimuth = azimuth_rad;
    point.elevation = elevation_rad;
    point.distance = distance;
    point.time_stamp = time_offset_ns;
    point.return_type = static_cast<uint8_t>(echo == 2 ? ReturnType::SECOND
                                                       : ReturnType::FIRST);
    return point;
  }

  const std::shared_ptr<const VanjeeSensorConfiguration> config_;
  /// select_timestamp 防御分支的 5s 节流锚(方法为 const,故 mutable)。
  mutable std::chrono::steady_clock::time_point last_stamp_scale_error_time_{};
  /// Double-buffered frames: the published cloud stays valid for the
  /// consumer while the next scan accumulates in the other buffer.
  std::array<NebulaPointCloudPtr, 2> frames_{};
  uint8_t active_frame_{0};
  uint64_t scan_timestamp_ns_{0};
  /// select_timestamp() 最近一次返回值(不清零),metadata 带出供 wrapper
  /// 时间尺度合理性门比对(票 07 票外加固)。
  uint64_t selected_scan_timestamp_ns_{0};
  bool scan_started_{false};

  /// Frame currently being accumulated.
  NebulaPointCloudPtr frame()
  {
    return frames_[active_frame_];
  }

private:
  void close_scan()
  {
    did_scan_complete_ = true;

    const double scan_timestamp_s =
      static_cast<double>(scan_timestamp_ns_ / 1'000'000'000ULL) +
      static_cast<double>(scan_timestamp_ns_ % 1'000'000'000ULL) / 1e9;

    if (pointcloud_callback_) {
      const bool measure_timing = config_ && config_->enable_debug_timing;
      std::optional<util::Stopwatch> callback_watch;
      if (measure_timing) {
        callback_watch.emplace();
      }
      pointcloud_callback_(frames_[active_frame_], scan_timestamp_s);
      if (callback_watch) {
        callback_time_ns_ += callback_watch->elapsed_ns();
      }
    }

    // Hand the published buffer to the consumer, switch to the other one.
    scan_started_ = false;
    scan_timestamp_ns_ = 0;
    active_frame_ ^= 1;
    frames_[active_frame_]->clear();
  }

  void reset_scan()
  {
    frames_[active_frame_]->clear();
    scan_started_ = false;
    scan_timestamp_ns_ = 0;
  }

  VanjeePacketDecodeResult finish(
    uint64_t decode_time_ns, util::expected<VanjeePacketMetadata, VanjeeDecodeError> result)
  {
    return {
      decode_time_ns - callback_time_ns_, callback_time_ns_, std::move(result)};
  }

  pointcloud_callback_t pointcloud_callback_;
  uint64_t callback_time_ns_{0};
  bool did_scan_complete_{false};
  uint16_t previous_circle_id_{0};
};

}  // namespace nebula::drivers

#endif  // VANJEE_DECODERS__VANJEE_DECODER_BASE_HPP_
