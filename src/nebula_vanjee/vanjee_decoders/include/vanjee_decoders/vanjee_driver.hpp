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

#ifndef VANJEE_DECODERS__VANJEE_DRIVER_HPP_
#define VANJEE_DECODERS__VANJEE_DRIVER_HPP_

#include "vanjee_decoders/vanjee_scan_decoder.hpp"

#include <vanjee_common/vanjee_common.hpp>

#include <memory>
#include <stdexcept>

namespace nebula::drivers
{

/// @brief Model-dispatching front end for the Vanjee decoders
/// (mirrors HesaiDriver of nebula_hesai_decoders).
class VanjeeDriver
{
public:
  /// @param sensor_configuration Validated sensor configuration
  /// @param calibration HA/VA tables; required for VANJEE_750, unused by 760
  /// @param pointcloud_cb Callback invoked with every completed scan
  /// @throws std::runtime_error on unsupported sensor models
  VanjeeDriver(
    const std::shared_ptr<const VanjeeSensorConfiguration> & sensor_configuration,
    const std::shared_ptr<const VanjeeCalibrationConfiguration> & calibration,
    VanjeeScanDecoder::pointcloud_callback_t pointcloud_cb);

  VanjeePacketDecodeResult parse_cloud_packet(
    const std::vector<uint8_t> & packet, uint64_t receive_time_ns);

  Status get_status() const
  {
    return driver_status_;
  }

private:
  Status driver_status_{Status::NOT_INITIALIZED};
  std::shared_ptr<VanjeeScanDecoder> scan_decoder_;
};

}  // namespace nebula::drivers

#endif  // VANJEE_DECODERS__VANJEE_DRIVER_HPP_
