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

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/fluid_pressure.hpp"
#include "sura_diagnostics/sensor_diagnostics_base.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using sensor_msgs::msg::FluidPressure;
using sura_diagnostics::SensorDiagnosticsBase;
using sura_diagnostics::bool_string;
using sura_diagnostics::finite_value;
using sura_diagnostics::fixed_string;
using sura_diagnostics::key_value;

namespace sura_diagnostics
{

class PressureDiagnostics : public SensorDiagnosticsBase<FluidPressure>
{
public:
  explicit PressureDiagnostics(const rclcpp::NodeOptions & options)
  : SensorDiagnosticsBase(
      "pressure_diagnostics", "", "", "/Sensors/Pressure", "pressure", 0.8, 0.2, options)
  {
    declare_parameter<double>("surface_pressure", 101325.0);
    declare_parameter<double>("fluid_density", 1000.0);
    declare_parameter<double>("gravity", 9.80665);
  }

private:
  Evaluation evaluate_message(const FluidPressure & msg) override
  {
    const auto pressure = static_cast<double>(msg.fluid_pressure);
    const auto variance = static_cast<double>(msg.variance);
    const auto density = get_parameter("fluid_density").as_double();
    const auto gravity = get_parameter("gravity").as_double();
    const auto surface_pressure = get_parameter("surface_pressure").as_double();

    const auto finite_pressure = finite_value(pressure);
    const auto valid_pressure = finite_pressure && pressure > 0.0;
    const auto valid_variance = variance == 0.0 || (std::isfinite(variance) && variance > 0.0);
    const auto valid_parameters = density > 0.0 && gravity > 0.0;
    const auto depth = valid_parameters && finite_pressure ?
      (pressure - surface_pressure) / (density * gravity) :
      std::numeric_limits<double>::quiet_NaN();

    unsigned char level = DiagnosticStatus::OK;
    std::string message = "Pressure data healthy";
    if (!valid_pressure) {
      level = DiagnosticStatus::ERROR;
      message = "Pressure data contains invalid pressure";
    } else if (!valid_variance) {
      level = DiagnosticStatus::ERROR;
      message = "Pressure variance is invalid";
    } else if (!valid_parameters) {
      level = DiagnosticStatus::ERROR;
      message = "Pressure conversion parameters are invalid";
    }

    std::vector<KeyValue> values = {
      key_value("fluid_pressure", fixed_string(pressure, 3)),
      key_value("variance", fixed_string(variance, 6)),
      key_value("surface_pressure", fixed_string(surface_pressure, 3)),
      key_value("estimated_depth", fixed_string(depth, 6)),
      key_value("valid_pressure", bool_string(valid_pressure)),
      key_value("valid_variance", bool_string(valid_variance)),
    };
    return {level, message, values};
  }
};

}  // namespace sura_diagnostics

RCLCPP_COMPONENTS_REGISTER_NODE(sura_diagnostics::PressureDiagnostics)
