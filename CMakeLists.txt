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
find_package(rclcpp_components REQUIRED)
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
  rclcpp_components
  sensor_msgs
  std_msgs
  std_srvs
  sura_msgs
  visualization_msgs
)

# All the nodes are in one library, so that they can share one process. Each one also has its own
# executable, with the name of its file.
add_library(${PROJECT_NAME} SHARED
  src/aruco_pose_diagnostics.cpp
  src/battery_status_diagnostics.cpp
  src/controller_debug_diagnostics.cpp
  src/dvl_altitude_diagnostics.cpp
  src/dvl_diagnostics.cpp
  src/effective_points_diagnostics.cpp
  src/front_obstacle_diagnostics.cpp
  src/global_diagnostics_aggregator.cpp
  src/gps_diagnostics.cpp
  src/hardware_components_diagnostics.cpp
  src/imu_diagnostics.cpp
  src/leak_sensors_diagnostics.cpp
  src/navigation_limits_diagnostics.cpp
  src/odometry_diagnostics.cpp
  src/odometry_jump_diagnostics.cpp
  src/pressure_diagnostics.cpp
  src/robot_watchdog.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} ${COMMON_DEPENDENCIES})

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::ArucoPoseDiagnostics" EXECUTABLE aruco_pose_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::BatteryStatusDiagnostics" EXECUTABLE battery_status_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::ControllerDebugDiagnostics" EXECUTABLE controller_debug_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::DvlAltitudeDiagnostics" EXECUTABLE dvl_altitude_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::DvlDiagnostics" EXECUTABLE dvl_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::EffectivePointsDiagnostics" EXECUTABLE effective_points_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::FrontObstacleDiagnostics" EXECUTABLE front_obstacle_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::GlobalDiagnosticsAggregator" EXECUTABLE global_diagnostics_aggregator)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::GpsDiagnostics" EXECUTABLE gps_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::HardwareComponentsDiagnostics" EXECUTABLE hardware_components_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::ImuDiagnostics" EXECUTABLE imu_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::LeakSensorsDiagnostics" EXECUTABLE leak_sensors_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::NavigationLimitsDiagnostics" EXECUTABLE navigation_limits_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::OdometryDiagnostics" EXECUTABLE odometry_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::OdometryJumpDiagnostics" EXECUTABLE odometry_jump_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::PressureDiagnostics" EXECUTABLE pressure_diagnostics)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sura_diagnostics::RobotWatchdogNode" EXECUTABLE robot_watchdog)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
