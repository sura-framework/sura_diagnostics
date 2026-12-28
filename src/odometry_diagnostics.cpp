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
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sura_diagnostics/sensor_diagnostics_base.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using nav_msgs::msg::Odometry;
using sura_diagnostics::SensorDiagnosticsBase;
using sura_diagnostics::finite_values;
using sura_diagnostics::fixed_string;
using sura_diagnostics::key_value;

namespace sura_diagnostics
{

class OdometryDiagnostics : public SensorDiagnosticsBase<Odometry>
{
public:
  explicit OdometryDiagnostics(const rclcpp::NodeOptions & options)
  : SensorDiagnosticsBase(
      "odometry_diagnostics", "", "", "/Navigation/FastLIO/Odometry", "fastlio", 5.0, 1.0, options)
  {
  }

private:
  Evaluation evaluate_message(const Odometry & msg) override
  {
    const auto & position = msg.pose.pose.position;
    const auto & orientation = msg.pose.pose.orientation;
    const auto & linear = msg.twist.twist.linear;
    const auto & angular = msg.twist.twist.angular;
    const bool finite = finite_values({
      position.x, position.y, position.z,
      orientation.x, orientation.y, orientation.z, orientation.w,
      linear.x, linear.y, linear.z,
      angular.x, angular.y, angular.z,
    });
    const double quaternion_norm = std::sqrt(
      orientation.x * orientation.x + orientation.y * orientation.y +
      orientation.z * orientation.z + orientation.w * orientation.w);
    const bool valid_orientation =
      std::isfinite(quaternion_norm) && quaternion_norm >= 0.9 && quaternion_norm <= 1.1;

    const auto level = finite && valid_orientation ?
      DiagnosticStatus::OK : DiagnosticStatus::ERROR;
    const std::string message = finite && valid_orientation ?
      "FastLIO odometry healthy" : "FastLIO odometry contains invalid values";
    std::vector<KeyValue> values = {
      key_value("frame_id", msg.header.frame_id),
      key_value("child_frame_id", msg.child_frame_id),
      key_value("position_x", fixed_string(position.x, 3)),
      key_value("position_y", fixed_string(position.y, 3)),
      key_value("position_z", fixed_string(position.z, 3)),
      key_value("quaternion_norm", fixed_string(quaternion_norm, 3)),
    };
    return {level, message, values};
  }
};

}  // namespace sura_diagnostics

RCLCPP_COMPONENTS_REGISTER_NODE(sura_diagnostics::OdometryDiagnostics)
