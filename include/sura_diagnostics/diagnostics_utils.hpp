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

#pragma once

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/key_value.hpp"

namespace sura_diagnostics
{

inline bool finite_value(double value)
{
  return std::isfinite(value);
}

inline bool finite_values(const std::vector<double> & values)
{
  for (const auto value : values) {
    if (!finite_value(value)) {
      return false;
    }
  }
  return true;
}

template<typename ArrayT>
std::vector<double> covariance_diagonal_values(const ArrayT & covariance, const std::size_t size)
{
  std::vector<double> values;
  values.reserve(size);
  for (std::size_t index = 0; index < size; ++index) {
    values.push_back(static_cast<double>(covariance[index * size + index]));
  }
  return values;
}

inline diagnostic_msgs::msg::KeyValue key_value(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  return item;
}

inline std::string strip_slashes(const std::string & value)
{
  const auto first = value.find_first_not_of('/');
  if (first == std::string::npos) {
    return "";
  }
  const auto last = value.find_last_not_of('/');
  return value.substr(first, last - first + 1);
}

inline std::string prefixed_diagnostic_name(
  const std::string & robot_namespace, const std::string & diagnostic_name)
{
  const auto normalized_namespace = strip_slashes(robot_namespace);
  const auto normalized_name = strip_slashes(diagnostic_name);
  if (normalized_namespace.empty()) {
    return "/" + normalized_name;
  }
  return "/" + normalized_namespace + "/" + normalized_name;
}

inline std::string bool_string(bool value)
{
  return value ? "true" : "false";
}

inline std::string fixed_string(double value, int precision)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(precision) << value;
  return stream.str();
}

inline std::string optional_fixed_string(bool has_value, double value, int precision)
{
  if (!has_value) {
    return "none";
  }
  return fixed_string(value, precision);
}

template<typename T>
std::string numeric_string(T value)
{
  return std::to_string(value);
}

}  // namespace sura_diagnostics
