// Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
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

#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "sura_diagnostics/sensor_diagnostics_base.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using sensor_msgs::msg::NavSatFix;
using sensor_msgs::msg::NavSatStatus;
using sura_diagnostics::SensorDiagnosticsBase;
using sura_diagnostics::bool_string;
using sura_diagnostics::finite_values;
using sura_diagnostics::fixed_string;
using sura_diagnostics::key_value;

namespace sura_diagnostics
{

class GpsDiagnostics : public SensorDiagnosticsBase<NavSatFix>
{
public:
  explicit GpsDiagnostics(const rclcpp::NodeOptions & options)
  : SensorDiagnosticsBase(
      "gps_diagnostics", "", "", "/Sensors/GPS", "gps", 0.8, 0.2, options)
  {
  }

private:
  Evaluation evaluate_message(const NavSatFix & msg) override
  {
    const auto finite_fix = finite_values({msg.latitude, msg.longitude, msg.altitude});
    const auto valid_range =
      -90.0 <= msg.latitude && msg.latitude <= 90.0 &&
      -180.0 <= msg.longitude && msg.longitude <= 180.0;
    const auto has_fix = msg.status.status >= NavSatStatus::STATUS_FIX;

    unsigned char level = DiagnosticStatus::OK;
    std::string message = "GPS data healthy";
    if (!finite_fix || !valid_range) {
      level = DiagnosticStatus::ERROR;
      message = "GPS fix contains invalid coordinates";
    } else if (!has_fix) {
      level = DiagnosticStatus::WARN;
      message = "GPS has no fix";
    }

    std::vector<KeyValue> values = {
      key_value("latitude", fixed_string(msg.latitude, 9)),
      key_value("longitude", fixed_string(msg.longitude, 9)),
      key_value("altitude", fixed_string(msg.altitude, 3)),
      key_value("status", std::to_string(static_cast<int>(msg.status.status))),
      key_value("service", std::to_string(static_cast<int>(msg.status.service))),
      key_value("has_fix", bool_string(has_fix)),
      key_value("valid_coordinates", bool_string(finite_fix && valid_range)),
    };
    return {level, message, values};
  }
};

}  // namespace sura_diagnostics

RCLCPP_COMPONENTS_REGISTER_NODE(sura_diagnostics::GpsDiagnostics)
