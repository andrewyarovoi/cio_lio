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

#include "cio_lio_core/imu_preintegration.hpp"

namespace cio_lio::core {

void integrate_step(ImuPreintegratedDelta& state, const Eigen::Vector3d& accel_measured,
                    const Eigen::Vector3d& gyro_measured, const ImuBias& bias, double dt) {
  const Eigen::Vector3d a = accel_measured - bias.accelerometer;
  const Eigen::Vector3d w = gyro_measured - bias.gyroscope;

  // state.v/state.p are accumulated in the FIXED frame at the start of the
  // preintegration window ("frame i"); a/w are raw measurements in the CURRENT body
  // frame. Rotate the frame-i delta velocity back into the current body frame before
  // combining it with the current-body-frame acceleration.
  const Eigen::Vector3d v_body = state.R.inverse() * state.v;

  const Eigen::Vector3d xi_p = v_body * dt + 0.5 * a * dt * dt;
  const Eigen::Vector3d xi_v = a * dt;
  const Eigen::Vector3d xi_R = w * dt;

  // Update p/v using the rotation *before* this step's update -- see the doc comment on
  // this ordering pitfall in imu_preintegration.hpp.
  state.p = state.p + state.R * xi_p;
  state.v = state.v + state.R * xi_v;
  state.R = state.R * Sophus::SO3d::exp(xi_R);
}

PredictedState predict_absolute(const Sophus::SE3d& state_i_pose, const Eigen::Vector3d& state_i_velocity,
                                const ImuPreintegratedDelta& delta, const Eigen::Vector3d& gravity_vec,
                                double total_dt) {
  const Sophus::SO3d& R_i = state_i_pose.so3();
  // gravity_vec is world-frame; delta.p/delta.v and state_i_velocity are all frame-i
  // (state_i's own body frame) -- express gravity's contribution in that same frame
  // before combining, then rotate the combined position delta into world at the end.
  const Eigen::Vector3d gravity_frame_i = R_i.inverse() * gravity_vec;

  const Eigen::Vector3d v_j_frame_i = state_i_velocity + delta.v + gravity_frame_i * total_dt;
  const Eigen::Vector3d p_j_frame_i =
      state_i_velocity * total_dt + delta.p + 0.5 * gravity_frame_i * total_dt * total_dt;

  PredictedState result;
  result.pose = Sophus::SE3d(R_i * delta.R, state_i_pose.translation() + R_i * p_j_frame_i);
  // Convert the frame-i-referenced velocity to state_j's own body frame (delta.R maps
  // frame i to frame j, so delta.R.inverse() maps a frame-i vector to frame j), matching
  // the body-frame State::velocity convention used elsewhere in this codebase.
  result.velocity = delta.R.inverse() * v_j_frame_i;
  return result;
}

void integrate_dense(const ImuSampleBuffer& samples, const Sophus::SE3d& state_i_pose,
                     const Eigen::Vector3d& state_i_velocity, const Nsec& state_i_time, const Nsec& target_time,
                     const ImuBias& bias, const Eigen::Vector3d& gravity_vec, DenseTrajectoryBuffer& out,
                     Eigen::Vector3d* end_velocity,
                     bool constant_velocity_position,
                     double min_imu_dt,
                     double max_imu_dt) {
  out.reset();
  const double t0 = to_seconds(state_i_time);
  out.push_back(t0, state_i_pose);
  if (end_velocity != nullptr) {
    *end_velocity = state_i_velocity;
  }

  const double t_target = to_seconds(target_time);
  double last_t = t0;
  Eigen::Vector3d last_gyro = bias.gyroscope;
  bool have_sample = false;

  if (constant_velocity_position) {
    // Safety filter for large LiDAR gaps: position uses constant body-frame velocity while
    // orientation still integrates the IMU gyroscopes (unless an individual IMU gap itself
    // exceeds max_imu_dt, in which case orientation is held across that missing IMU gap).
    Sophus::SO3d R_curr = state_i_pose.so3();
    Eigen::Vector3d p_curr = state_i_pose.translation();
    for (const auto& sample : samples.samples()) {
      if (!sample.acceleration.allFinite() || !sample.angular_velocity.allFinite()) {
        continue;
      }
      const double t = to_seconds(sample.time);
      const double dt = t - last_t;
      if (dt <= 0.0 || (min_imu_dt > 0.0 && dt < min_imu_dt)) {
        continue;
      }
      p_curr += R_curr * state_i_velocity * dt;
      if (max_imu_dt <= 0.0 || dt <= max_imu_dt) {
        const Eigen::Vector3d w = sample.angular_velocity - bias.gyroscope;
        R_curr = R_curr * Sophus::SO3d::exp(w * dt);
        last_gyro = sample.angular_velocity;
        have_sample = true;
      }
      out.push_back(t, Sophus::SE3d(R_curr, p_curr));
      last_t = t;
    }
    const double trailing_dt = t_target - last_t;
    if (trailing_dt > 0.0) {
      p_curr += R_curr * state_i_velocity * trailing_dt;
      if (have_sample && (max_imu_dt <= 0.0 || trailing_dt <= max_imu_dt)) {
        const Eigen::Vector3d w = last_gyro - bias.gyroscope;
        R_curr = R_curr * Sophus::SO3d::exp(w * trailing_dt);
      }
      out.push_back(t_target, Sophus::SE3d(R_curr, p_curr));
    }
    return;
  }

  ImuPreintegratedDelta delta;
  // Fallback (no samples at all): a net-zero-after-debiasing reading, the closest
  // available substitute for "no information".
  Eigen::Vector3d last_accel = bias.accelerometer;
  for (const auto& sample : samples.samples()) {
    if (!sample.acceleration.allFinite() || !sample.angular_velocity.allFinite()) {
      continue;
    }
    const double t = to_seconds(sample.time);
    const double dt = t - last_t;
    if (dt <= 0.0 || (min_imu_dt > 0.0 && dt < min_imu_dt)) {
      // Out-of-order, duplicate, or artificially close timestamp -- skip.
      continue;
    }
    if (max_imu_dt > 0.0 && dt > max_imu_dt) {
      // Large IMU dropout: coast at constant world velocity and constant orientation.
      const Eigen::Vector3d coast_accel =
          bias.accelerometer - (state_i_pose.so3() * delta.R).inverse() * gravity_vec;
      integrate_step(delta, coast_accel, bias.gyroscope, bias, dt);
    } else {
      integrate_step(delta, sample.acceleration, sample.angular_velocity, bias, dt);
      last_accel = sample.acceleration;
      last_gyro = sample.angular_velocity;
      have_sample = true;
    }
    const PredictedState predicted = predict_absolute(state_i_pose, state_i_velocity, delta, gravity_vec, t - t0);
    out.push_back(t, predicted.pose);
    if (end_velocity != nullptr) {
      *end_velocity = predicted.velocity;
    }
    last_t = t;
  }

  const double trailing_dt = t_target - last_t;
  if (trailing_dt > 0.0) {
    if (max_imu_dt > 0.0 && trailing_dt > max_imu_dt) {
      const Eigen::Vector3d coast_accel =
          bias.accelerometer - (state_i_pose.so3() * delta.R).inverse() * gravity_vec;
      integrate_step(delta, coast_accel, bias.gyroscope, bias, trailing_dt);
    } else {
      const Eigen::Vector3d hold_accel = have_sample ? last_accel : bias.accelerometer;
      const Eigen::Vector3d hold_gyro = have_sample ? last_gyro : bias.gyroscope;
      integrate_step(delta, hold_accel, hold_gyro, bias, trailing_dt);
    }
    const PredictedState predicted =
        predict_absolute(state_i_pose, state_i_velocity, delta, gravity_vec, t_target - t0);
    out.push_back(t_target, predicted.pose);
    if (end_velocity != nullptr) {
      *end_velocity = predicted.velocity;
    }
  }
}

} // namespace cio_lio::core
