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
project(cio_lio_core LANGUAGES C CXX)

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

option(CIO_LIO_CORE_BUILD_TESTS "Build cio_lio_core C++ tests" ON)
option(CIO_LIO_CORE_FETCH_CONTENT_DEPS
       "Fetch dependencies via FetchContent instead of using find_package" OFF)
option(CIO_LIO_CORE_BUILD_AMENT_PACKAGE
       "Register this build as an ament/colcon package (OFF for plain CMake consumers, e.g. the Python build)"
       ON)
# Task 94: off for deploy (no ICPDebugInfo, and none of cio_lio_ros' 12 cio_lio/debug/* publishers); development and
# benchmark builds turn it on (-DCIO_LIO_CORE_ENABLE_DEBUG_TOPICS=ON): cio_lio_bench's diagnostic columns need it.
option(CIO_LIO_CORE_ENABLE_DEBUG_TOPICS
       "Expose LIO::ICPDebugInfo for ICP state inspection (consumed by cio_lio_ros' debug topics)" OFF)

include(cmake/dependencies.cmake)
include(cmake/compat_target_sources.cmake)

find_package(TBB REQUIRED CONFIG)

set(CIO_LIO_CORE_MAP_IS_IMPORTED FALSE)
if(TARGET cio_lio_map::map)
  set(CIO_LIO_CORE_MAP_IS_IMPORTED TRUE)
else()
  # QUIET: ament_package() always emits a minimally-valid Config.cmake even when
  # cio_lio_map skipped exporting its targets (see the FetchContent gate in
  # cio_lio_map/CMakeLists.txt) -- so cio_lio_map_FOUND alone is not a reliable signal.
  # Check for the actual imported target after the call instead.
  find_package(cio_lio_map QUIET CONFIG)
  if(TARGET cio_lio_map::map)
    set(CIO_LIO_CORE_MAP_IS_IMPORTED TRUE)
  else()
    # Either cio_lio_map isn't installed as a sibling colcon package yet, or it was built
    # with CIO_LIO_MAP_FETCH_CONTENT_DEPS=ON and therefore didn't export itself (its own
    # Eigen3/Sophus FetchContent targets aren't re-exportable). Either way, fall back to
    # pulling it in from the sibling source dir. This produces a plain (non-imported)
    # build-tree cio_lio_map target, which cannot itself be re-exported below.
    # Force its own ament packaging off: nested inside our configure, it must
    # behave as a plain CMake subproject rather than register a second package.
    set(CIO_LIO_MAP_BUILD_AMENT_PACKAGE OFF)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../cio_lio_map
                     ${CMAKE_CURRENT_BINARY_DIR}/cio_lio_map_subbuild)
  endif()
endif()

add_library(cio_lio_core STATIC)

add_library(cio_lio_core::core ALIAS cio_lio_core)

compat_target_sources(
  cio_lio_core
  PRIVATE src/cloud_deskewing.cpp
    src/imu_preintegration.cpp
    src/lio.cpp
    src/pose_covariance.cpp
    src/preprocess_scan.cpp
    src/process_timestamps.cpp
    src/voxel_map_stats.cpp
  PUBLIC
  FILE_SET
  HEADERS
  FILES include/cio_lio_core/cloud_deskewing.hpp
    include/cio_lio_core/imu_preintegration.hpp
    include/cio_lio_core/lio.hpp
    include/cio_lio_core/lio_config_fields.hpp
    include/cio_lio_core/pose_covariance.hpp
    include/cio_lio_core/preprocess_scan.hpp
    include/cio_lio_core/process_timestamps.hpp
    include/cio_lio_core/profiler.hpp
    include/cio_lio_core/voxel_map_stats.hpp
  BASE_DIRS include)

target_link_libraries(
  cio_lio_core
  # PUBLIC, not PRIVATE: lio.hpp (a public header) includes <tbb/task_arena.h> directly, so
  # TBB's include dirs must propagate to every consumer (cio_lio_core_tests, cio_lio_ros,
  # the pybind module) -- PRIVATE only worked where TBB happens to be found via the compiler's
  # default system include paths (e.g. an apt-installed /usr/include/tbb), which isn't the case
  # when TBB is fetched via FetchContent into a build-tree-local directory (as in CI).
  PUBLIC TBB::tbb cio_lio_map::map)

if(CIO_LIO_CORE_ENABLE_DEBUG_TOPICS)
  target_compile_definitions(cio_lio_core PUBLIC CIO_LIO_ENABLE_DEBUG_TOPICS=1)
endif()

target_compile_features(cio_lio_core PUBLIC cxx_std_20)

set_target_properties(cio_lio_core PROPERTIES POSITION_INDEPENDENT_CODE ON
                                              EXPORT_NAME core)

if(CIO_LIO_CORE_BUILD_AMENT_PACKAGE)
  find_package(ament_cmake REQUIRED)

  # Only export cio_lio_core as a find_package-able CMake package when every one of
  # its PUBLIC-linked dependencies (TBB, cio_lio_map) is itself an imported target from
  # a real system install -- a raw FetchContent/sibling-subdirectory build-tree target
  # cannot be included in install(EXPORT). Mirrors the equivalent gate in
  # cio_lio_map/CMakeLists.txt.
  if(NOT CIO_LIO_CORE_USED_FETCH_CONTENT AND CIO_LIO_CORE_MAP_IS_IMPORTED
     AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.23")
    install(
      TARGETS cio_lio_core
      EXPORT cio_lio_coreTargets
      FILE_SET HEADERS)

    ament_export_targets(cio_lio_coreTargets HAS_LIBRARY_TARGET)
    ament_export_dependencies(cio_lio_map TBB)
  endif()

  # Task 98: the Apache-2.0 license, its NOTICE and the third-party licenses go with every installed package.
  install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../LICENSE ${CMAKE_CURRENT_SOURCE_DIR}/../NOTICE
                ${CMAKE_CURRENT_SOURCE_DIR}/../THIRD_PARTY_LICENSES.md DESTINATION share/${PROJECT_NAME})
  ament_package()
endif()

if(CIO_LIO_CORE_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
