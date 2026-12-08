// Copyright (c) 2026 Jacopo Cioni.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance
// with the License. You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software distributed under the License is distributed
// on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for
// the specific language governing permissions and limitations under the License.

#pragma once

#include "cio_lio_core/lio.hpp"

namespace cio_lio::tests {

/** Task 92: the LIO::Config defaults became the standard configuration (T86). The unit tests were written against the
 *  earlier defaults - one 1 m resolution, no viewpoint gate, no initialization phase, no pose covariance - and set
 *  only what each of them is about on top: this is that configuration, so that each test keeps checking what it was
 *  written for. */
inline cio_lio::core::LIO::Config unitTestConfig() {
  cio_lio::core::LIO::Config config;
  config.initialization_phase = false;
  config.max_num_threads = 0;
  config.voxel_size = 1.0;
  config.preprocess_voxel_size = 1.0;
  config.icp_voxel_multiplier = 1;
  config.convergence_criterion = 1e-5;
  config.pose_cov = false;
  config.quad_n_ratio = 0.0;
  config.map_update_min_translation = 0.0;
  config.map_update_min_rotation = 0.0;
  config.pose_cov_drift_trans = 0.0;
  config.pose_cov_drift_pitch = 0.0;
  config.imu_integration_max_gap = 0.0;
  config.min_lidar_dt = 0.0;
  config.min_imu_dt = 0.0;
  config.max_imu_dt = 0.0;
  return config;
}

} // namespace cio_lio::tests
