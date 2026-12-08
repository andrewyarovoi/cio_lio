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

#include "cio_lio_map/util.hpp"

#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include <vector>

namespace cio_lio::core {

using cio_lio::map::ImuBias;
using cio_lio::map::ImuControl;
using cio_lio::map::Nsec;
using cio_lio::map::to_seconds;

/** Reusable, reserve()-backed buffer of raw IMU samples accumulated between two LiDAR
 *  scans. Populated by LIO::add_imu_measurement() alongside (not instead of)
 *  interval_stats, and reset at the same point interval_stats is reset (inside
 *  LIO::preprocess()'s locked snapshot section) -- see Task 45. Replayed once per scan
 *  by integrate_dense() to build the dense IMU-rate trajectory used for the ICP initial
 *  guess and per-point deskew interpolation. */
class ImuSampleBuffer {
public:
  explicit ImuSampleBuffer(size_t max_expected_samples = 64) { samples_.reserve(max_expected_samples); }

  /** Clears element count only -- does not release the reserved capacity. */
  void reset() { samples_.clear(); }
  void push_back(const ImuControl& sample) { samples_.push_back(sample); }

  const std::vector<ImuControl>& samples() const { return samples_; }
  bool empty() const { return samples_.empty(); }

private:
  std::vector<ImuControl> samples_;
};

/** Preintegrated IMU delta accumulated by repeated calls to integrate_step(), starting
 *  from identity (R = identity, p = v = 0). R is the delta rotation from the start of
 *  the preintegration window to the current step. p/v are the delta position/velocity,
 *  expressed in that SAME starting frame throughout accumulation (not the rotating
 *  current-body frame) -- i.e. the standard "frame i" preintegration convention also
 *  used internally by gtsam::PreintegratedImuMeasurements. gravity is intentionally not
 *  compensated for here -- it's added once, as a function of total elapsed time, in
 *  predict_absolute(), not once per sample. */
struct ImuPreintegratedDelta {
  Sophus::SO3d R = Sophus::SO3d();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
};

/** Single-step on-manifold IMU preintegration update. Advances `state` by one real IMU
 *  sample of length `dt` seconds (`accel_measured`/`gyro_measured` are raw, not yet
 *  bias-corrected -- `bias` is subtracted here). All rotation math goes through
 *  Sophus::SO3d::exp -- never a hand-rolled Rodrigues formula.
 *
 *  Ordering matters: p/v are updated using the delta rotation *before* this step's
 *  update (mirrors gtsam's retract(), which uses the current ΔR to rotate the position/
 *  velocity increments, then updates ΔR last). Updating R first would silently corrupt
 *  every subsequent step. */
void integrate_step(ImuPreintegratedDelta& state, const Eigen::Vector3d& accel_measured,
                    const Eigen::Vector3d& gyro_measured, const ImuBias& bias, double dt);

/** Composes a preintegrated delta with an absolute state at time i to predict the
 *  absolute state at time i + total_dt, including gravity's contribution over that span.
 *
 *  Convention (matches how cio_lio_core::State::velocity is used elsewhere in this
 *  codebase, e.g. relative_motion() in lio.cpp): both `state_i_velocity` (input) and the
 *  returned velocity are expressed in the CURRENT pose's own body frame at each end --
 *  i.e. `state_i_velocity` is in state_i's body frame, and the returned velocity is in
 *  the *predicted* (state_j's) body frame, not gravity/world-referenced NavState
 *  velocity as in a direct reading of gtsam::NavState. `state_i_pose`/`gravity_vec` are
 *  both in world/map frame. */
struct PredictedState {
  Sophus::SE3d pose;
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};

PredictedState predict_absolute(const Sophus::SE3d& state_i_pose, const Eigen::Vector3d& state_i_velocity,
                                const ImuPreintegratedDelta& delta, const Eigen::Vector3d& gravity_vec,
                                double total_dt);

/** Dense, IMU-rate trajectory: one pose per sample in the replayed ImuSampleBuffer, plus
 *  the starting pose at index 0. Reusable, reserve()-backed like ImuSampleBuffer --
 *  reset() and refill via integrate_dense() once per scan, no per-scan heap allocation
 *  after warm-up (see Task 45's acceptance criteria on steady-state allocations). */
class DenseTrajectoryBuffer {
public:
  explicit DenseTrajectoryBuffer(size_t max_expected_samples = 64) {
    times_.reserve(max_expected_samples + 1);
    poses_.reserve(max_expected_samples + 1);
  }

  void reset() {
    times_.clear();
    poses_.clear();
  }
  void push_back(double t, const Sophus::SE3d& pose) {
    times_.push_back(t);
    poses_.push_back(pose);
  }

  const std::vector<double>& times() const { return times_; }
  const std::vector<Sophus::SE3d>& poses() const { return poses_; }
  bool empty() const { return times_.empty(); }

private:
  std::vector<double> times_;
  std::vector<Sophus::SE3d> poses_;
};

/** Replays `samples` through integrate_step()/predict_absolute() to build the dense
 *  IMU-rate trajectory starting from (state_i_pose, state_i_velocity) at `state_i_time`,
 *  up to `target_time` (the current LiDAR scan's timestamp), written into `out` (reset()
 *  first). `out.poses().back()` is the ICP initial guess (already an absolute pose, in
 *  the same frame as `state_i_pose` -- composed via predict_absolute(), not something
 *  the caller needs to multiply onto anything itself); the whole buffer feeds deskewing
 *  via cio_lio_core::interpolate() (cloud_deskewing.hpp).
 *
 *  If the last real sample's timestamp is earlier than `target_time` (there is always
 *  some such gap in practice -- IMU sampling doesn't line up exactly with LiDAR scan
 *  boundaries), one final step "coasts" the already-accumulated delta forward at zero
 *  additional specific force/angular velocity (holds the last known body-frame velocity
 *  constant) to reach `target_time` exactly -- silently truncating the trajectory at the
 *  last real sample instead would systematically under-predict motion by however much
 *  happens in that trailing gap. Samples with non-positive dt to the previous sample
 *  (out-of-order/duplicate timestamps) are skipped, matching add_imu_measurement()'s own
 *  out-of-order handling. If `samples` is empty, this reduces to a single zero-motion
 *  coast step from `state_i_time` to `target_time`.
 *
 *  Task 83: a non-null `end_velocity` receives the predicted velocity at the last pose of
 *  `out`, in that pose's body frame (PredictedState::velocity), or `state_i_velocity` if
 *  the trajectory has no step. */
void integrate_dense(const ImuSampleBuffer& samples, const Sophus::SE3d& state_i_pose,
                     const Eigen::Vector3d& state_i_velocity, const Nsec& state_i_time, const Nsec& target_time,
                     const ImuBias& bias, const Eigen::Vector3d& gravity_vec, DenseTrajectoryBuffer& out,
                     Eigen::Vector3d* end_velocity = nullptr,
                     bool constant_velocity_position = false,
                     double min_imu_dt = 0.0,
                     double max_imu_dt = 0.0);

} // namespace cio_lio::core
