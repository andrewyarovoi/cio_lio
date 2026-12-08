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

add_executable(cio_lio_core_tests)

compat_target_sources(
  cio_lio_core_tests
  PRIVATE test_process_timestamps.cpp
          test_lio_config.cpp
          test_preprocess_scan.cpp
          test_imu_integration.cpp
          test_imu_preintegration.cpp
          test_register_scan.cpp
          test_pose_covariance.cpp
  PUBLIC
  FILE_SET
  HEADERS
  FILES eigen_approx.hpp synthetic_clouds.hpp
  BASE_DIRS .)

target_link_libraries(cio_lio_core_tests PRIVATE cio_lio_core::core
                                                 Catch2::Catch2WithMain)

target_compile_features(cio_lio_core_tests PRIVATE cxx_std_20)

# Task 45: opt-in cross-validation of imu_preintegration.hpp against
# gtsam::PreintegratedImuMeasurements -- GTSAM is heavy to link against just for a test,
# so this defaults OFF (unlike CIO_LIO_CORE_BUILD_TESTS itself, which is ON by default).
# Never linked into the shipped cio_lio_core library, only this test executable.
option(CIO_LIO_CORE_BUILD_GTSAM_VALIDATION_TEST
       "Build the GTSAM cross-validation test cases in test_imu_preintegration.cpp (test-only GTSAM dependency)"
       OFF)
if(CIO_LIO_CORE_BUILD_GTSAM_VALIDATION_TEST)
  find_package(GTSAM 4.2 REQUIRED)
  target_compile_definitions(cio_lio_core_tests PRIVATE CIO_LIO_CORE_GTSAM_VALIDATION)
  target_link_libraries(cio_lio_core_tests PRIVATE gtsam)
endif()

catch_discover_tests(cio_lio_core_tests)
