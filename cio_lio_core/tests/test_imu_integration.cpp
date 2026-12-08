// Copyright (c) 2026 Jacopo Cioni.
// SPDX-License-Identifier: Apache-2.0 AND MIT
//
// Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance
// with the License. You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software distributed under the License is distributed
// on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for
// the specific language governing permissions and limitations under the License.
//
// This file is derived from RKO-LIO (https://github.com/PRBonn/rko_lio), distributed under the following
// license:
//
// MIT License
//
// Copyright (c) 2025 Meher V.R. Malladi.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "unit_test_config.hpp"
#include "eigen_approx.hpp"
#include "cio_lio_core/lio.hpp"
#include "cio_lio_map/util.hpp"
#include "synthetic_clouds.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <cstdint>
#include <limits>

using cio_lio::core::GRAVITY_MAG;
using cio_lio::core::ImuControl;
using cio_lio::core::LIO;
using cio_lio::core::Nsec;
using cio_lio::core::TimestampVector;
using cio_lio::core::to_seconds;
using cio_lio::core::Vector3dVector;
using cio_lio::tests::approx_equal;
using cio_lio::tests::make_hollow_cube;
using Catch::Matchers::WithinAbs;

using cio_lio::tests::unitTestConfig;

namespace {
LIO::Config default_config() {
  LIO::Config cfg = unitTestConfig();
  cfg.min_range = 0.5;
  cfg.max_range = 50.0;
  cfg.voxel_size = 0.5;
  cfg.preprocess_voxel_size = 0.5;
  cfg.deskew = true;
  return cfg;
}

inline Nsec ns_from_seconds(double s) { return Nsec(static_cast<int64_t>(std::llround(s * 1e9))); }
} // namespace

TEST_CASE("IMU before first LiDAR is silently dropped", "[imu_integration]") {
  LIO lio(default_config());
  for (int i = 0; i < 5; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(0.01 * (i + 1));
    m.acceleration = {0.0, 0.0, GRAVITY_MAG};
    m.angular_velocity = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }
  REQUIRE(lio.interval_stats.imu_count == 0);
}

TEST_CASE("Static IMU at rest: gravity is compensated", "[imu_integration]") {
  LIO lio(default_config());
  // Bootstrap as if a first lidar scan had been registered.
  lio.lidar_state.time = ns_from_seconds(1.0);

  constexpr int N = 50;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + 0.01 * (i + 1));
    m.acceleration = {0.0, 0.0, GRAVITY_MAG};
    m.angular_velocity = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }

  REQUIRE(lio.interval_stats.imu_count == N);
  REQUIRE(lio.interval_stats.body_acceleration_sum.norm() < 1e-9);
  REQUIRE_THAT(lio.interval_stats.imu_acceleration_sum.z(), WithinAbs(N * GRAVITY_MAG, 1e-6));
}

TEST_CASE("Pure rotation: gyro integration matches exp(omega*T)", "[imu_integration]") {
  LIO lio(default_config());
  lio.lidar_state.time = ns_from_seconds(1.0);

  const Eigen::Vector3d omega(0.0, 0.0, 0.5);
  constexpr int N = 100;
  constexpr double dt = 0.01;
  const double T = N * dt;

  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + dt * (i + 1));
    m.angular_velocity = omega;
    m.acceleration = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }

  const Sophus::SO3d expected = Sophus::SO3d::exp(omega * T);
  REQUIRE(approx_equal(lio.imu_state.pose.so3(), expected, 1e-9));
  REQUIRE_THAT(to_seconds(lio.imu_state.time), WithinAbs(1.0 + T, 1e-12));
}

TEST_CASE("Gyro bias is subtracted before integration", "[imu_integration]") {
  LIO lio(default_config());
  lio.lidar_state.time = ns_from_seconds(1.0);
  lio.imu_bias.gyroscope = {0.1, -0.2, 0.05};

  const Eigen::Vector3d measured(0.5, 0.3, 0.1);
  constexpr int N = 50;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + 0.01 * (i + 1));
    m.angular_velocity = measured;
    m.acceleration = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }

  const Eigen::Vector3d expected = measured - lio.imu_bias.gyroscope;
  const Eigen::Vector3d avg = lio.interval_stats.angular_velocity_sum / lio.interval_stats.imu_count;
  REQUIRE(approx_equal(avg, expected, 1e-12));
}

TEST_CASE("Extrinsic overload: identity extrinsic delegates to base-frame", "[imu_integration]") {
  LIO lio(default_config());
  lio.lidar_state.time = ns_from_seconds(1.0);

  const Sophus::SE3d identity_extrinsic;
  const Eigen::Vector3d omega(0.1, 0.2, 0.3);

  constexpr int N = 10;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + 0.01 * (i + 1));
    m.angular_velocity = omega;
    m.acceleration = {0.0, 0.0, GRAVITY_MAG};
    lio.add_imu_measurement(identity_extrinsic, m);
  }

  // Identity-extrinsic short-circuits straight into the base-frame overload,
  // bypassing the extrinsic-overload's first-sample skip.
  REQUIRE(lio.interval_stats.imu_count == N);
  const Eigen::Vector3d avg_gyro = lio.interval_stats.angular_velocity_sum / lio.interval_stats.imu_count;
  REQUIRE(approx_equal(avg_gyro, omega, 1e-12));
}

TEST_CASE("Extrinsic overload: pure-rotation extrinsic transforms omega", "[imu_integration]") {
  LIO lio(default_config());
  lio.lidar_state.time = ns_from_seconds(1.0);

  const Sophus::SO3d R = Sophus::SO3d::rotX(M_PI / 2.0);
  const Sophus::SE3d extrinsic_imu2base(R, Eigen::Vector3d::Zero());

  const Eigen::Vector3d omega_imu(0.0, 0.0, 1.0);
  const Eigen::Vector3d expected_base = R * omega_imu;

  // First extrinsic call is dropped (primes _last_real_imu_time); feed N+1 to get N integrated.
  constexpr int N = 20;
  for (int i = 0; i < N + 1; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + 0.01 * (i + 1));
    m.angular_velocity = omega_imu;
    m.acceleration = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(extrinsic_imu2base, m);
  }

  REQUIRE(lio.interval_stats.imu_count == N);
  const Eigen::Vector3d avg_gyro = lio.interval_stats.angular_velocity_sum / lio.interval_stats.imu_count;
  REQUIRE(approx_equal(avg_gyro, expected_base, 1e-9));
}

// TODO: lever-arm centripetal correction (omega x (omega x r)) for translational extrinsic.

TEST_CASE("Static IMU at rest: imu_state translation stays zero", "[imu_integration]") {
  LIO lio(default_config());
  // Bootstrap as if a first lidar scan had been registered. The first add_imu_measurement
  // hits the lazy-init branch and anchors imu_state.pose = identity, velocity = 0.
  lio.lidar_state.time = ns_from_seconds(1.0);

  constexpr int N = 50;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + 0.01 * (i + 1));
    m.acceleration = {0.0, 0.0, GRAVITY_MAG};
    m.angular_velocity = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }

  REQUIRE(lio.interval_stats.imu_count == N);
  REQUIRE(lio.imu_state.pose.translation().norm() < 1e-9);
  REQUIRE(lio.imu_state.velocity.norm() < 1e-9);
}

TEST_CASE("Constant body acceleration: position grows as 0.5 * a * t^2", "[imu_integration]") {
  LIO lio(default_config());
  // Bootstrap as if a first lidar scan had been registered with identity pose.
  lio.lidar_state.time = ns_from_seconds(1.0);

  constexpr double a_x = 0.5; // m/s^2 in body x
  constexpr int N = 100;
  constexpr double dt = 0.01;
  const double T = N * dt;

  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + dt * (i + 1));
    // Raw IMU acceleration: body accel + gravity (so compensated_accel comes out (a_x, 0, 0)).
    m.acceleration = {a_x, 0.0, GRAVITY_MAG};
    m.angular_velocity = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }

  // Tolerance reflects Euler-step truncation error: each step's position picks up
  // a_x * dt^2 / 2 and the integrator effectively uses pre-step velocity, so the
  // accumulated error after N steps is ~N * dt^2 * a_x / 2 = T * dt * a_x / 2.
  const double pos_tol = N * dt * dt * a_x;
  const double vel_tol = 1e-9;
  REQUIRE(lio.interval_stats.imu_count == N);
  REQUIRE_THAT(lio.imu_state.pose.translation().x(), WithinAbs(0.5 * a_x * T * T, pos_tol));
  REQUIRE(std::abs(lio.imu_state.pose.translation().y()) < 1e-9);
  REQUIRE(std::abs(lio.imu_state.pose.translation().z()) < 1e-9);
  REQUIRE_THAT(lio.imu_state.velocity.x(), WithinAbs(a_x * T, vel_tol));
  REQUIRE(std::abs(lio.imu_state.velocity.y()) < 1e-9);
  REQUIRE(std::abs(lio.imu_state.velocity.z()) < 1e-9);
}

TEST_CASE("register_scan resets imu_state to optimized pose", "[imu_integration]") {
  // Mirrors the "Identity registration" test in test_register_scan.cpp: register the
  // same hollow-cube cloud twice with a static IMU between them, then assert that
  // imu_state was re-anchored to lidar_state at scan end.
  LIO lio(unitTestConfig());
  const auto cloud = make_hollow_cube();

  constexpr double FIRST_SCAN_END = 0.1;
  constexpr double DT = 1.0;
  constexpr double SECOND_SCAN_END = FIRST_SCAN_END + DT;

  // Build per-point timestamps for the first scan (linspace from 0 to FIRST_SCAN_END).
  TimestampVector ts1;
  ts1.reserve(cloud.size());
  for (size_t i = 0; i < cloud.size(); ++i) {
    const double frac = cloud.size() == 1
                            ? 0.0
                            : static_cast<double>(i) / static_cast<double>(cloud.size() - 1);
    ts1.emplace_back(ns_from_seconds(FIRST_SCAN_END * frac));
  }
  lio.register_scan(cloud, ts1);

  // Static IMU samples between the two scans. Use enough samples that interval_stats
  // is well-formed for the inter-scan filter.
  constexpr int N = 10;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    const double frac = static_cast<double>(i) / static_cast<double>(N - 1);
    m.time = ns_from_seconds(FIRST_SCAN_END + 0.05 + (DT - 0.1) * frac);
    m.acceleration = {0.0, 0.0, GRAVITY_MAG};
    m.angular_velocity = Eigen::Vector3d::Zero();
    lio.add_imu_measurement(m);
  }

  // Single-instant timestamps for the second scan -> deskewing is identity.
  const TimestampVector ts2(cloud.size(), ns_from_seconds(SECOND_SCAN_END));
  lio.register_scan(cloud, ts2);

  REQUIRE(lio.poses_with_timestamps.size() == 2);
  REQUIRE(approx_equal(lio.imu_state.pose, lio.lidar_state.pose, 1e-12));
  REQUIRE_THAT(to_seconds(lio.imu_state.time), WithinAbs(to_seconds(lio.lidar_state.time), 1e-12));
  REQUIRE(approx_equal(lio.imu_state.velocity, lio.lidar_state.velocity, 1e-12));
  REQUIRE(approx_equal(lio.imu_state.angular_velocity, lio.lidar_state.angular_velocity, 1e-12));
  REQUIRE(approx_equal(lio.imu_state.linear_acceleration, lio.lidar_state.linear_acceleration, 1e-12));
}

TEST_CASE("Safety filter: gap > imu_integration_max_gap transitions position to constant velocity while preserving gyro orientation",
          "[imu_integration][safety_filter]") {
  LIO::Config cfg = default_config();
  cfg.imu_integration_max_gap = 0.25;
  cfg.min_imu_dt = 1e-4;
  cfg.max_imu_dt = 0.1;

  LIO lio(cfg);
  lio.lidar_state.time = ns_from_seconds(1.0);
  lio.lidar_state.velocity = {2.0, 0.0, 0.0};

  // 0.5 s gap (> 0.25 s) at 100 Hz (dt = 0.01 s) with huge bogus linear accel (5 m/s^2) and pure yaw rate (0.4 rad/s).
  constexpr int N = 50;
  constexpr double dt = 0.01;
  const double yaw_rate = 0.4;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + dt * (i + 1));
    m.acceleration = {5.0, 0.0, GRAVITY_MAG};
    m.angular_velocity = {0.0, 0.0, yaw_rate};
    lio.add_imu_measurement(m);
  }

  // After 0.25s, imu_state should have stopped integrating the 5.0 m/s^2 accel into velocity/position
  // and used constant-velocity position instead, while yaw orientation continues integrating to 0.4 * 0.5 = 0.2 rad.
  const Sophus::SO3d expected_rot = Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw_rate * 0.5));
  REQUIRE(approx_equal(lio.imu_state.pose.so3(), expected_rot, 1e-6));
  // With pure accel integration over 0.5 s, v_x would be 2.0 + 5.0*0.5 = 4.5 m/s.
  // With the 0.25s cap, v_x stops growing at ~2.0 + 5.0*0.25 = 3.25 m/s.
  REQUIRE(lio.imu_state.velocity.x() < 3.4);

  // Also test integrate_dense directly with constant_velocity_position = true across a 0.5 s scan gap.
  cio_lio::core::ImuSampleBuffer buf;
  for (int i = 0; i < N; ++i) {
    ImuControl m;
    m.time = ns_from_seconds(1.0 + dt * (i + 1));
    m.acceleration = {5.0, 0.0, GRAVITY_MAG};
    m.angular_velocity = {0.0, 0.0, yaw_rate};
    buf.push_back(m);
  }
  cio_lio::core::DenseTrajectoryBuffer dense;
  Eigen::Vector3d end_vel = Eigen::Vector3d::Zero();
  cio_lio::core::integrate_dense(buf, Sophus::SE3d{}, Eigen::Vector3d(2.0, 0.0, 0.0), ns_from_seconds(1.0),
                                 ns_from_seconds(1.5), lio.imu_bias, cio_lio::core::gravity(), dense, &end_vel,
                                 /*constant_velocity_position=*/true, 1e-4, 0.1);
  // Final orientation must match gyro integration (0.2 rad yaw).
  REQUIRE(approx_equal(dense.poses().back().so3(), expected_rot, 1e-6));
  // Constant speed 2.0 m/s over 0.5 s along turning heading -> arc length <= 1.0 m (whereas accel 5 m/s^2 would give ~1.625 m).
  REQUIRE(dense.poses().back().translation().norm() <= 1.0 + 1e-6);
  REQUIRE(approx_equal(end_vel, Eigen::Vector3d(2.0, 0.0, 0.0), 1e-9));
}

TEST_CASE("IMU hardening: drops NaN, out-of-order, too-close, and spike samples", "[imu_integration][hardening]") {
  LIO::Config cfg = default_config();
  cfg.min_imu_dt = 1e-3;
  cfg.max_imu_accel = 50.0;
  cfg.max_imu_gyro = 20.0;

  LIO lio(cfg);
  lio.lidar_state.time = ns_from_seconds(1.0);

  // Valid sample at 1.01
  ImuControl valid;
  valid.time = ns_from_seconds(1.01);
  valid.acceleration = {0.0, 0.0, GRAVITY_MAG};
  lio.add_imu_measurement(valid);
  REQUIRE(lio.interval_stats.imu_count == 1);

  // NaN sample -> dropped
  ImuControl nan_imu = valid;
  nan_imu.time = ns_from_seconds(1.02);
  nan_imu.acceleration.x() = std::numeric_limits<double>::quiet_NaN();
  lio.add_imu_measurement(nan_imu);
  REQUIRE(lio.interval_stats.imu_count == 1);

  // Spike accel -> dropped
  ImuControl spike_imu = valid;
  spike_imu.time = ns_from_seconds(1.02);
  spike_imu.acceleration.x() = 200.0;
  lio.add_imu_measurement(spike_imu);
  REQUIRE(lio.interval_stats.imu_count == 1);

  // Out-of-order sample -> dropped
  ImuControl past_imu = valid;
  past_imu.time = ns_from_seconds(1.005);
  lio.add_imu_measurement(past_imu);
  REQUIRE(lio.interval_stats.imu_count == 1);

  // Too-close sample (0.0001 s < min_imu_dt=0.001 s) -> dropped
  ImuControl close_imu = valid;
  close_imu.time = ns_from_seconds(1.0101);
  lio.add_imu_measurement(close_imu);
  REQUIRE(lio.interval_stats.imu_count == 1);
}
