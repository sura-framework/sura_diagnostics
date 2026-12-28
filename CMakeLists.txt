# Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.8)
project(sura_diagnostics)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sura_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(include)

set(COMMON_DEPENDENCIES
  controller_manager_msgs
  diagnostic_msgs
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  sura_msgs
  visualization_msgs
)

set(DIAGNOSTIC_EXECUTABLES
  aruco_pose_diagnostics
  battery_status_diagnostics
  controller_debug_diagnostics
  dvl_altitude_diagnostics
  dvl_diagnostics
  effective_points_diagnostics
  front_obstacle_diagnostics
  gps_diagnostics
  global_diagnostics_aggregator
  hardware_components_diagnostics
  imu_diagnostics
  leak_sensors_diagnostics
  navigation_limits_diagnostics
  odometry_diagnostics
  odometry_jump_diagnostics
  pressure_diagnostics
  robot_watchdog
)

foreach(target ${DIAGNOSTIC_EXECUTABLES})
  add_executable(${target} src/${target}.cpp)
  target_compile_features(${target} PUBLIC cxx_std_17)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(${target} ${COMMON_DEPENDENCIES})
endforeach()

install(TARGETS ${DIAGNOSTIC_EXECUTABLES}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
