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
project(cio_lio_map LANGUAGES C CXX)

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

option(CIO_LIO_MAP_BUILD_TESTS "Build cio_lio_map C++ tests" ON)
option(CIO_LIO_MAP_FETCH_CONTENT_DEPS
       "Fetch dependencies via FetchContent instead of using find_package" OFF)
option(CIO_LIO_MAP_BUILD_AMENT_PACKAGE
       "Register this build as an ament/colcon package (OFF for plain CMake consumers, e.g. the Python build)"
       ON)

include(cmake/dependencies.cmake)
include(cmake/compat_target_sources.cmake)

find_package(Eigen3 3.4 REQUIRED CONFIG)
find_package(Sophus REQUIRED CONFIG)
find_package(TBB REQUIRED CONFIG)

add_subdirectory(Bonxai/bonxai_core)

add_library(cio_lio_map STATIC)

add_library(cio_lio_map::map ALIAS cio_lio_map)

compat_target_sources(
  cio_lio_map
  PRIVATE src/bonxai_local_map.cpp
    src/covariance_informed_cell.cpp
    src/voxel_down_sample.cpp
    src/voxel_gaussian.cpp
    src/decoupled_voxel_index.cpp
    src/voxel_grouping.cpp
  PUBLIC
  FILE_SET
  HEADERS
  FILES include/cio_lio_map/bonxai_local_map.hpp
    include/cio_lio_map/cell_model_config.hpp
    include/cio_lio_map/covariance_informed_cell.hpp
    include/cio_lio_map/decoupled_voxel_index.hpp
    include/cio_lio_map/util.hpp
    include/cio_lio_map/voxel_cell.hpp
    include/cio_lio_map/voxel_down_sample.hpp
    include/cio_lio_map/voxel_gaussian.hpp
    include/cio_lio_map/voxel_grouping.hpp
    include/cio_lio_map/voxel_multiplier_math.hpp
  BASE_DIRS include)

target_link_libraries(
  cio_lio_map
  PUBLIC bonxai_core Sophus::Sophus Eigen3::Eigen
  PRIVATE TBB::tbb)

target_compile_features(cio_lio_map PUBLIC cxx_std_20)

set_target_properties(cio_lio_map PROPERTIES POSITION_INDEPENDENT_CODE ON
                                             EXPORT_NAME map)

if(CIO_LIO_MAP_BUILD_AMENT_PACKAGE)
  find_package(ament_cmake REQUIRED)

  # FetchContent-built Eigen3/Sophus produce plain (non-imported) build-tree
  # targets that cannot themselves be re-exported via install(EXPORT). Only
  # attempt to export cio_lio_map as a find_package-able CMake package when its
  # dependencies came from a real system install (rosdep) -- mirrors upstream's
  # original `NOT CIO_LIO_FETCH_CONTENT_DEPS` gate. In FetchContent mode,
  # downstream packages fall back to add_subdirectory-ing this package's
  # sources directly (see cio_lio_core/CMakeLists.txt).
  if(NOT CIO_LIO_MAP_USED_FETCH_CONTENT AND CMAKE_VERSION VERSION_GREATER_EQUAL "3.23")
    install(
      TARGETS cio_lio_map bonxai_core
      EXPORT cio_lio_mapTargets
      FILE_SET HEADERS)

    ament_export_targets(cio_lio_mapTargets HAS_LIBRARY_TARGET)
    ament_export_dependencies(Eigen3 Sophus TBB)

    # bonxai_core is header-only (INTERFACE) and declares no FILE_SET of its
    # own, so its public headers must be installed explicitly for the
    # INSTALL_INTERFACE include path referenced by its exported target to
    # resolve when cio_lio_core consumes cio_lio_map as a separate package.
    install(DIRECTORY Bonxai/bonxai_core/include/ DESTINATION include)
  endif()

  # Task 98: the Apache-2.0 license, its NOTICE and the third-party licenses go with every installed package.
  install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../LICENSE ${CMAKE_CURRENT_SOURCE_DIR}/../NOTICE
                ${CMAKE_CURRENT_SOURCE_DIR}/../THIRD_PARTY_LICENSES.md DESTINATION share/${PROJECT_NAME})
  ament_package()
endif()

if(CIO_LIO_MAP_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
