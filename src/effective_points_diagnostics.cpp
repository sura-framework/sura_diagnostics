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

#include <algorithm>
#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/int32.hpp"
#include "sura_diagnostics/diagnostics_utils.hpp"

namespace sura_diagnostics
{

class EffectivePointsDiagnostics : public rclcpp::Node
{
public:
  explicit EffectivePointsDiagnostics(const rclcpp::NodeOptions & options)
  : Node("effective_points_diagnostics", options)
  {
    declare_parameter<std::string>("robot_namespace", "");
    declare_parameter<std::string>("points_topic", "");
    declare_parameter<std::string>("hardware_id", "fastlio");
    declare_parameter<double>("publish_period", 1.0);
    declare_parameter<double>("stale_timeout", 3.0);
    declare_parameter<double>("window_seconds", 5.0);
    declare_parameter<int>("warn_min_effective_points", 20);

    points_topic_ = get_parameter("points_topic").as_string();
    const auto period = get_parameter("publish_period").as_double();
    subscription_ = create_subscription<std_msgs::msg::Int32>(
      points_topic_, rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Int32::SharedPtr msg) {
        const auto now = std::chrono::steady_clock::now();
        samples_.emplace_back(now, msg->data);
        last_sample_time_ = now;
        has_sample_ = true;
        drop_old_samples(now);
      });
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period),
      [this]() { publish_diagnostics(); });
  }

private:
  using Clock = std::chrono::steady_clock;

  void drop_old_samples(Clock::time_point now)
  {
    const auto window = get_parameter("window_seconds").as_double();
    while (!samples_.empty() &&
      std::chrono::duration<double>(now - samples_.front().first).count() > window)
    {
      samples_.pop_front();
    }
  }

  void publish_diagnostics()
  {
    const auto now = Clock::now();
    drop_old_samples(now);

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = get_clock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = sura_diagnostics::prefixed_diagnostic_name(
      get_parameter("robot_namespace").as_string(),
      "/Navigation/FastLIO/EffectivePoints");
    status.hardware_id = get_parameter("hardware_id").as_string();

    const auto age = has_sample_ ?
      std::chrono::duration<double>(now - last_sample_time_).count() : 0.0;
    const auto stale_timeout = get_parameter("stale_timeout").as_double();
    const auto warn_min = get_parameter("warn_min_effective_points").as_int();

    int minimum = 0;
    int zero_scans = 0;
    if (!samples_.empty()) {
      minimum = samples_.front().second;
      for (const auto & sample : samples_) {
        minimum = std::min(minimum, sample.second);
        if (sample.second == 0) {
          ++zero_scans;
        }
      }
    }

    if (!has_sample_ || age > stale_timeout) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
      status.message = "FastLIO effective point count is stale";
    } else if (zero_scans > 0) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "FastLIO found no effective points in a scan";
    } else if (minimum < warn_min) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "FastLIO effective point count is low";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "FastLIO effective point count is healthy";
    }

    status.values = {
      sura_diagnostics::key_value("points_topic", points_topic_),
      sura_diagnostics::key_value(
        "last_effective_points",
        !samples_.empty() ? std::to_string(samples_.back().second) : "none"),
      sura_diagnostics::key_value("minimum_effective_points", std::to_string(minimum)),
      sura_diagnostics::key_value("zero_point_scans", std::to_string(zero_scans)),
      sura_diagnostics::key_value("sample_count", std::to_string(samples_.size())),
      sura_diagnostics::key_value(
        "age_seconds", has_sample_ ? sura_diagnostics::fixed_string(age, 3) : "none"),
      sura_diagnostics::key_value(
        "window_seconds",
        sura_diagnostics::fixed_string(get_parameter("window_seconds").as_double(), 3)),
      sura_diagnostics::key_value("warn_min_effective_points", std::to_string(warn_min)),
    };
    array.status.push_back(status);
    diagnostics_pub_->publish(array);
  }

  std::string points_topic_;
  bool has_sample_ = false;
  Clock::time_point last_sample_time_;
  std::deque<std::pair<Clock::time_point, int>> samples_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sura_diagnostics

RCLCPP_COMPONENTS_REGISTER_NODE(sura_diagnostics::EffectivePointsDiagnostics)
