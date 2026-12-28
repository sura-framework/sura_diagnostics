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

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sura_diagnostics/diagnostics_utils.hpp"

namespace sura_diagnostics
{

class OdometryJumpDiagnostics : public rclcpp::Node
{
public:
  explicit OdometryJumpDiagnostics(const rclcpp::NodeOptions & options)
  : Node("odometry_jump_diagnostics", options)
  {
    declare_parameter<std::string>("robot_namespace", "");
    declare_parameter<std::string>("odometry_topic", "");
    declare_parameter<std::string>("hardware_id", "fastlio");
    declare_parameter<double>("publish_period", 1.0);
    declare_parameter<double>("stale_timeout", 3.0);
    declare_parameter<double>("max_gap_seconds", 1.0);
    declare_parameter<double>("hold_seconds", 5.0);
    declare_parameter<double>("warn_min_jump_m", 0.5);
    declare_parameter<double>("error_min_jump_m", 1.0);
    declare_parameter<double>("warn_max_speed_mps", 3.0);
    declare_parameter<double>("error_max_speed_mps", 6.0);

    odometry_topic_ = get_parameter("odometry_topic").as_string();
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odometry(*msg); });
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(get_parameter("publish_period").as_double()),
      [this]() { publish_diagnostics(); });
  }

private:
  using Clock = std::chrono::steady_clock;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

  void set_event(uint8_t level, const std::string & message)
  {
    if (level >= event_level_ || Clock::now() >= event_until_) {
      event_level_ = level;
      event_message_ = message;
    }
    event_until_ = Clock::now() +
      std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(get_parameter("hold_seconds").as_double()));
  }

  void on_odometry(const nav_msgs::msg::Odometry & msg)
  {
    const auto now = Clock::now();
    last_message_time_ = now;
    has_message_ = true;

    const auto & p = msg.pose.pose.position;
    const int64_t stamp_ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
      msg.header.stamp.nanosec;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      has_previous_ = false;
      set_event(Status::ERROR, "FastLIO odometry position is not finite");
      return;
    }
    if (stamp_ns <= 0) {
      has_previous_ = false;
      set_event(Status::WARN, "FastLIO odometry has no valid timestamp");
      return;
    }

    if (has_previous_ && msg.header.frame_id == previous_frame_) {
      const double dt = static_cast<double>(stamp_ns - previous_stamp_ns_) * 1e-9;
      if (dt <= 0.0) {
        set_event(Status::WARN, "FastLIO odometry timestamps are not increasing");
      } else if (dt <= get_parameter("max_gap_seconds").as_double()) {
        const double distance = std::hypot(p.x - previous_x_, p.y - previous_y_);
        const double speed = distance / dt;
        last_distance_ = distance;
        last_dt_ = dt;
        last_speed_ = speed;
        if (distance > get_parameter("error_min_jump_m").as_double() &&
          speed > get_parameter("error_max_speed_mps").as_double())
        {
          trigger_distance_ = distance;
          trigger_dt_ = dt;
          trigger_speed_ = speed;
          set_event(Status::ERROR, "FastLIO odometry position jumped");
        } else if (distance > get_parameter("warn_min_jump_m").as_double() &&
          speed > get_parameter("warn_max_speed_mps").as_double())
        {
          trigger_distance_ = distance;
          trigger_dt_ = dt;
          trigger_speed_ = speed;
          set_event(Status::WARN, "FastLIO odometry position changed unusually fast");
        }
      }
    }

    previous_x_ = p.x;
    previous_y_ = p.y;
    previous_stamp_ns_ = stamp_ns;
    previous_frame_ = msg.header.frame_id;
    has_previous_ = true;
  }

  void publish_diagnostics()
  {
    const auto now = Clock::now();
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = get_clock()->now();
    Status status;
    status.name = sura_diagnostics::prefixed_diagnostic_name(
      get_parameter("robot_namespace").as_string(),
      "/Navigation/FastLIO/OdometryJump");
    status.hardware_id = get_parameter("hardware_id").as_string();

    const double age = has_message_ ?
      std::chrono::duration<double>(now - last_message_time_).count() : 0.0;
    if (!has_message_ || age > get_parameter("stale_timeout").as_double()) {
      status.level = Status::STALE;
      status.message = "FastLIO odometry is stale";
    } else if (now < event_until_) {
      status.level = event_level_;
      status.message = event_message_;
    } else {
      status.level = Status::OK;
      status.message = "FastLIO odometry has no detected position jump";
    }
    status.values = {
      sura_diagnostics::key_value("odometry_topic", odometry_topic_),
      sura_diagnostics::key_value("last_distance_m", sura_diagnostics::fixed_string(last_distance_, 3)),
      sura_diagnostics::key_value("last_dt_seconds", sura_diagnostics::fixed_string(last_dt_, 3)),
      sura_diagnostics::key_value("last_speed_mps", sura_diagnostics::fixed_string(last_speed_, 3)),
      sura_diagnostics::key_value("trigger_distance_m", sura_diagnostics::fixed_string(
        trigger_distance_, 3)),
      sura_diagnostics::key_value("trigger_dt_seconds", sura_diagnostics::fixed_string(trigger_dt_, 3)),
      sura_diagnostics::key_value("trigger_speed_mps", sura_diagnostics::fixed_string(
        trigger_speed_, 3)),
      sura_diagnostics::key_value("warn_min_jump_m", sura_diagnostics::fixed_string(
        get_parameter("warn_min_jump_m").as_double(), 3)),
      sura_diagnostics::key_value("error_min_jump_m", sura_diagnostics::fixed_string(
        get_parameter("error_min_jump_m").as_double(), 3)),
      sura_diagnostics::key_value("warn_max_speed_mps", sura_diagnostics::fixed_string(
        get_parameter("warn_max_speed_mps").as_double(), 3)),
      sura_diagnostics::key_value("error_max_speed_mps", sura_diagnostics::fixed_string(
        get_parameter("error_max_speed_mps").as_double(), 3)),
      sura_diagnostics::key_value("age_seconds", has_message_ ?
        sura_diagnostics::fixed_string(age, 3) : "none"),
    };
    array.status.push_back(status);
    diagnostics_pub_->publish(array);
  }

  std::string odometry_topic_;
  std::string previous_frame_;
  bool has_message_{false};
  bool has_previous_{false};
  Clock::time_point last_message_time_;
  Clock::time_point event_until_{};
  uint8_t event_level_{Status::OK};
  std::string event_message_;
  int64_t previous_stamp_ns_{0};
  double previous_x_{0.0};
  double previous_y_{0.0};
  double last_distance_{0.0};
  double last_dt_{0.0};
  double last_speed_{0.0};
  double trigger_distance_{0.0};
  double trigger_dt_{0.0};
  double trigger_speed_{0.0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sura_diagnostics

RCLCPP_COMPONENTS_REGISTER_NODE(sura_diagnostics::OdometryJumpDiagnostics)
