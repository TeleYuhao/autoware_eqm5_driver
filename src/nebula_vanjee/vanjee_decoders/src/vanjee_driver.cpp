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

#include "vanjee_decoders/vanjee_driver.hpp"

#include "vanjee_decoders/vanjee_decoder_750.hpp"
#include "vanjee_decoders/vanjee_decoder_760.hpp"

namespace nebula::drivers
{

VanjeeDriver::VanjeeDriver(
  const std::shared_ptr<const VanjeeSensorConfiguration> & sensor_configuration,
  const std::shared_ptr<const VanjeeCalibrationConfiguration> & calibration,
  VanjeeScanDecoder::pointcloud_callback_t pointcloud_cb)
{
  driver_status_ = Status::OK;

  switch (sensor_configuration->sensor_model) {
    case SensorModel::VANJEE_750:
      if (!calibration || calibration->rows() == 0) {
        driver_status_ = Status::INVALID_CALIBRATION_FILE;
        throw std::runtime_error(
          "Vanjee750 requires HA/VA calibration CSV files "
          "(calibration.horizontal_angle_file / vertical_angle_file)");
      }
      scan_decoder_ = std::make_shared<Vanjee750Decoder>(sensor_configuration, calibration);
      break;

    case SensorModel::VANJEE_760:
      scan_decoder_ = std::make_shared<Vanjee760Decoder>(sensor_configuration);
      break;

    case SensorModel::UNKNOWN:
      driver_status_ = Status::INVALID_SENSOR_MODEL;
      throw std::runtime_error("Invalid sensor model.");
      break;

    default:
      driver_status_ = Status::NOT_INITIALIZED;
      throw std::runtime_error("Driver not implemented for selected sensor.");
  }

  scan_decoder_->set_pointcloud_callback(std::move(pointcloud_cb));
}

VanjeePacketDecodeResult VanjeeDriver::parse_cloud_packet(
  const std::vector<uint8_t> & packet, uint64_t receive_time_ns)
{
  if (driver_status_ != Status::OK) {
    return {{}, {}, VanjeeDecodeError::PACKET_PARSE_FAILED};
  }
  return scan_decoder_->unpack(packet, receive_time_ns);
}

}  // namespace nebula::drivers
