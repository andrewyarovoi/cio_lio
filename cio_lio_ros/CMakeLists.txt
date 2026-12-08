# Copyright (c) 2026 Jacopo Cioni.
# SPDX-License-Identifier: Apache-2.0 AND MIT
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance
# with the License. You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software distributed under the License is distributed
# on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for
# the specific language governing permissions and limitations under the License.
#
# This file is derived from RKO-LIO (https://github.com/PRBonn/rko_lio), distributed under the following
# license:
#
# MIT License
#
# Copyright (c) 2025 Meher V.R. Malladi.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

cmake_minimum_required(VERSION 3.22.0)
project(cio_lio_ros LANGUAGES C CXX)

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

option(CIO_LIO_ROS_FETCH_CONTENT_DEPS
       "Fetch dependencies via FetchContent instead of using find_package" OFF)

include(cmake/dependencies.cmake)
include(cmake/compat_target_sources.cmake)

find_package(nlohmann_json REQUIRED CONFIG)

# Eigen3::Eigen / Sophus::Sophus are owned by cio_lio_map and are not resolved here
# directly: they flow in transitively via cio_lio_core::core -> cio_lio_map::map,
# both in the imported path (cio_lio_core exports cio_lio_map as a dependency, which
# itself exports Eigen3/Sophus) and in the sibling-source fallback path below (real
# build-tree targets, propagated via PUBLIC target_link_libraries). Resolving them
# here too would race the fallback's FetchContent and fail with a duplicate
# Sophus::Sophus/Eigen3::Eigen target error.

find_package(ament_cmake REQUIRED)

set(CIO_LIO_ROS_CORE_IS_IMPORTED FALSE)
if(TARGET cio_lio_core::core)
  set(CIO_LIO_ROS_CORE_IS_IMPORTED TRUE)
else()
  # QUIET: ament_package() always emits a minimally-valid Config.cmake even when
  # cio_lio_core skipped exporting its targets (see the FetchContent gate in
  # cio_lio_core/CMakeLists.txt) -- so finding the package is not a reliable signal.
  # Check for the actual imported target after the call instead.
  find_package(cio_lio_core QUIET CONFIG)
  if(TARGET cio_lio_core::core)
    set(CIO_LIO_ROS_CORE_IS_IMPORTED TRUE)
  else()
    # cio_lio_core was built with CIO_LIO_CORE_FETCH_CONTENT_DEPS=ON (or its own
    # cio_lio_map dependency wasn't importable) and therefore didn't export itself.
    # Fall back to pulling it in from the sibling source dir. Force its (and its own
    # cio_lio_map fallback's) ament packaging off: nested here, they must behave as
    # plain CMake subprojects rather than register a second/third package.
    set(CIO_LIO_CORE_BUILD_AMENT_PACKAGE OFF)
    set(CIO_LIO_MAP_BUILD_AMENT_PACKAGE OFF)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../cio_lio_core
                     ${CMAKE_CURRENT_BINARY_DIR}/cio_lio_core_subbuild)
  endif()
endif()

if(NOT TARGET Eigen3::Eigen)
  find_package(Eigen3 3.4 REQUIRED CONFIG)
endif()
if(NOT TARGET Sophus::Sophus)
  find_package(Sophus REQUIRED CONFIG)
endif()
if(NOT TARGET TBB::tbb)
  find_package(TBB REQUIRED CONFIG)
endif()

find_package(rclcpp REQUIRED CONFIG)
find_package(std_msgs REQUIRED CONFIG)
find_package(std_srvs REQUIRED CONFIG)
find_package(tf2 REQUIRED CONFIG)
find_package(tf2_ros REQUIRED CONFIG)
find_package(sensor_msgs REQUIRED CONFIG)
find_package(nav_msgs REQUIRED CONFIG)
find_package(geometry_msgs REQUIRED CONFIG)
find_package(rosbag2_cpp REQUIRED CONFIG)
find_package(rosbag2_storage REQUIRED CONFIG)
find_package(rclcpp_components REQUIRED CONFIG)
find_package(visualization_msgs REQUIRED CONFIG)
find_package(cio_lio_msgs REQUIRED CONFIG)

# library: cio_lio_ros::utils
add_library(cio_lio_ros_utils STATIC)
add_library(cio_lio_ros::utils ALIAS cio_lio_ros_utils)
compat_target_sources(
  cio_lio_ros_utils
  PRIVATE src/utils/point_cloud_read.cpp src/utils/point_cloud_write.cpp src/utils/rosbag.cpp
  PUBLIC
  FILE_SET
  HEADERS
  FILES include/cio_lio_ros/utils/point_cloud_read.hpp
        include/cio_lio_ros/utils/point_cloud_write.hpp
        include/cio_lio_ros/utils/ros_vectors.hpp
        include/cio_lio_ros/utils/rosbag.hpp
        include/cio_lio_ros/utils/time.hpp
        include/cio_lio_ros/utils/transforms.hpp
        include/cio_lio_ros/utils/utils.hpp
  BASE_DIRS include)
target_link_libraries(
  cio_lio_ros_utils
  PUBLIC # ros deps
         ${sensor_msgs_TARGETS}
         rclcpp::rclcpp
         rosbag2_cpp::rosbag2_cpp
         rosbag2_storage::rosbag2_storage
         sensor_msgs::sensor_msgs_library
         tf2::tf2
         tf2_ros::static_transform_broadcaster_node
         tf2_ros::tf2_ros
         # ros deps end
         Sophus::Sophus
         Eigen3::Eigen)
set_target_properties(cio_lio_ros_utils PROPERTIES POSITION_INDEPENDENT_CODE ON
                                                    EXPORT_NAME ros::utils)

# library: cio_lio_ros::ros
add_library(cio_lio_ros STATIC)
add_library(cio_lio_ros::ros ALIAS cio_lio_ros)

compat_target_sources(
  cio_lio_ros
  PRIVATE src/base_node.cpp src/threaded_node.cpp src/utils/truth_init.cpp
  PUBLIC
  FILE_SET
  HEADERS
  FILES include/cio_lio_ros/base_node.hpp include/cio_lio_ros/threaded_node.hpp
        include/cio_lio_ros/utils/truth_init.hpp
  BASE_DIRS include)

# CIO_LIO_ENABLE_DEBUG_TOPICS is inherited transitively as a PUBLIC compile
# definition from cio_lio_core::core, which owns that option.

target_link_libraries(
  cio_lio_ros
  PRIVATE nlohmann_json::nlohmann_json
  PUBLIC cio_lio_ros::utils
         # ros deps
         ${geometry_msgs_TARGETS}
         ${nav_msgs_TARGETS}
         ${sensor_msgs_TARGETS}
         ${std_msgs_TARGETS}
         ${std_srvs_TARGETS}
         ${visualization_msgs_TARGETS}
         ${cio_lio_msgs_TARGETS}
         rclcpp::rclcpp
         sensor_msgs::sensor_msgs_library
         tf2::tf2
         tf2_ros::static_transform_broadcaster_node
         tf2_ros::tf2_ros
         # ros deps end
         cio_lio_core::core
         Sophus::Sophus
         Eigen3::Eigen
         )

set_target_properties(cio_lio_ros PROPERTIES POSITION_INDEPENDENT_CODE ON
                                             EXPORT_NAME ros)

# executable: offline_node
add_executable(cio_lio_offline_node src/offline_node.cpp)
target_link_libraries(cio_lio_offline_node PRIVATE cio_lio_ros::ros)
set_target_properties(cio_lio_offline_node PROPERTIES POSITION_INDEPENDENT_CODE ON)

# executable: synchronous benchmark runner (cio_lio_step.md §9)
add_executable(cio_lio_bench src/bench.cpp)
target_link_libraries(cio_lio_bench PRIVATE cio_lio_ros::ros)
set_target_properties(cio_lio_bench PROPERTIES POSITION_INDEPENDENT_CODE ON)

# executable: the odometry parameter table for the documentation (Task 94, scripts/update_parameter_docs.py)
add_executable(cio_lio_parameters src/print_parameters.cpp)
target_link_libraries(cio_lio_parameters PRIVATE cio_lio_core::core)

# component: online_node_component
add_library(cio_lio_online_node_component SHARED src/online_node.cpp)
target_link_libraries(
  cio_lio_online_node_component
  PRIVATE cio_lio_ros::ros
          # ros deps
          rclcpp_components::component rclcpp_components::component_manager)

# component: online_imu_rate_node_component
add_library(cio_lio_online_imu_rate_node_component SHARED src/online_imu_rate_node.cpp)
target_link_libraries(
  cio_lio_online_imu_rate_node_component
  PRIVATE cio_lio_ros::ros
          # ros deps
          rclcpp_components::component rclcpp_components::component_manager)

# ament macros cannot be in a CMake subdirectory, even rclcpp
rclcpp_components_register_node(
  cio_lio_online_node_component
  PLUGIN
  "cio_lio::ros::OnlineNode"
  EXECUTABLE
  online_node)

rclcpp_components_register_node(
  cio_lio_online_imu_rate_node_component
  PLUGIN
  "cio_lio::ros::OnlineImuRateNode"
  EXECUTABLE
  online_imu_rate_node)

if(NOT CIO_LIO_ROS_USED_FETCH_CONTENT AND CIO_LIO_ROS_CORE_IS_IMPORTED
   AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.23")
  install(
    TARGETS cio_lio_ros cio_lio_ros_utils
    EXPORT cio_lio_rosTargets
    FILE_SET HEADERS)

  ament_export_targets(cio_lio_rosTargets HAS_LIBRARY_TARGET)
  ament_export_dependencies(
    cio_lio_core
    rclcpp
    std_msgs
    std_srvs
    tf2
    tf2_ros
    sensor_msgs
    nav_msgs
    geometry_msgs
    rosbag2_cpp
    rosbag2_storage
    visualization_msgs
    cio_lio_msgs)
endif()

install(TARGETS cio_lio_online_node_component cio_lio_online_imu_rate_node_component
                cio_lio_offline_node cio_lio_bench cio_lio_parameters
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/cio_lio_ros)
# Task 98: the Apache-2.0 license, its NOTICE and the third-party licenses go with every installed package.
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../LICENSE ${CMAKE_CURRENT_SOURCE_DIR}/../NOTICE
              ${CMAKE_CURRENT_SOURCE_DIR}/../THIRD_PARTY_LICENSES.md DESTINATION share/cio_lio_ros)

ament_package()
