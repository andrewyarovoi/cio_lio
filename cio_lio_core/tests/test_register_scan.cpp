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
#include "synthetic_clouds.hpp"
#include <algorithm>
#include <atomic>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <cstdint>
#include <chrono>
#include <random>
#include <stdexcept>
#include <stop_token>
#include <thread>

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
inline Nsec ns_from_seconds(double s) { return Nsec(static_cast<int64_t>(std::llround(s * 1e9))); }
}

namespace {
// dt between consecutive scans, used to derive the IMU values that produce a
// given initial-guess pose. With v0 = 0 the kinematic model collapses to
//   tau.head = a * DT^2 / 2,  tau.tail = omega * DT,  initial_guess = SE3::exp(tau).
constexpr double DT = 1.0;
constexpr double FIRST_SCAN_END = 0.1;
constexpr double SECOND_SCAN_END = FIRST_SCAN_END + DT;

TimestampVector linspace_timestamps(size_t n, double t_start, double t_end) {
  TimestampVector ts;
  ts.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    const double frac = n == 1 ? 0.0 : static_cast<double>(i) / static_cast<double>(n - 1);
    ts.emplace_back(ns_from_seconds(t_start + (t_end - t_start) * frac));
  }
  return ts;
}

// Single-instant timestamps for the second scan: deskewing reduces to identity
// when every point shares end_time.
TimestampVector instant_timestamps(size_t n, double t) {
  return TimestampVector(n, ns_from_seconds(t));
}

void feed_imu(LIO& lio, double t_start, double t_end, int n,
              const Eigen::Vector3d& acceleration, const Eigen::Vector3d& angular_velocity) {
  for (int i = 0; i < n; ++i) {
    ImuControl m;
    const double frac = n == 1 ? 0.0 : static_cast<double>(i) / static_cast<double>(n - 1);
    m.time = ns_from_seconds(t_start + (t_end - t_start) * frac);
    m.acceleration = acceleration;
    m.angular_velocity = angular_velocity;
    lio.add_imu_measurement(m);
  }
}

void feed_static_imu(LIO& lio, double t_start, double t_end, int n) {
  feed_imu(lio, t_start, t_end, n, {0.0, 0.0, GRAVITY_MAG}, Eigen::Vector3d::Zero());
}

// Same as feed_imu but with per-sample Gaussian noise added to accel and gyro.
// Seed is fixed at the call site so the test is deterministic.
void feed_imu_noisy(LIO& lio, double t_start, double t_end, int n,
                    const Eigen::Vector3d& acceleration, const Eigen::Vector3d& angular_velocity,
                    double accel_stddev, double gyro_stddev, uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> a_noise(0.0, accel_stddev);
  std::normal_distribution<double> g_noise(0.0, gyro_stddev);
  for (int i = 0; i < n; ++i) {
    ImuControl m;
    const double frac = n == 1 ? 0.0 : static_cast<double>(i) / static_cast<double>(n - 1);
    m.time = ns_from_seconds(t_start + (t_end - t_start) * frac);
    m.acceleration = acceleration + Eigen::Vector3d{a_noise(rng), a_noise(rng), a_noise(rng)};
    m.angular_velocity = angular_velocity + Eigen::Vector3d{g_noise(rng), g_noise(rng), g_noise(rng)};
    lio.add_imu_measurement(m);
  }
}

// Noise levels for the [!mayfail] robustness variants. Small enough that ICP
// should still close the gap to ground truth; large enough to perturb the
// IMU-derived initial guess noticeably.
constexpr double NOISY_ACCEL_STDDEV = 0.05; // m/s^2
constexpr double NOISY_GYRO_STDDEV = 5e-3;  // rad/s

// Shared body for the preprocessing correctness checks below: same combined translation+rotation scenario as
// "Full SE(3): translation + rotation combined", parameterized on cfg (the map voxels are 0.3 m, the caller sets
// the preprocessing resolutions).
Sophus::SE3d run_full_se3_case(LIO::Config cfg) {
  cfg.voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  const double yaw = 3.0 * M_PI / 180.0;
  const Eigen::Vector3d t(0.5, 0.3, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  const Eigen::Vector3d omega(0.0, 0.0, yaw / DT);
  feed_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, omega);

  const Sophus::SE3d T_expected(Sophus::SO3d::rotZ(yaw), t);
  const Sophus::SE3d T_inv = T_expected.inverse();
  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(T_inv * p);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));
  return lio.lidar_state.pose;
}
} // namespace

TEST_CASE("First scan: empty map -> populated, single pose at lidar_state.time", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();
  const auto ts = linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END);

  REQUIRE(lio.map.empty());
  REQUIRE(lio.poses_with_timestamps.empty());

  lio.register_scan(cloud, ts);

  REQUIRE_FALSE(lio.map.empty());
  REQUIRE(lio.poses_with_timestamps.size() == 1);
  REQUIRE_THAT(to_seconds(lio.lidar_state.time), WithinAbs(FIRST_SCAN_END, 1e-9));
  REQUIRE(approx_equal(lio.lidar_state.pose, Sophus::SE3d{}, 1e-12));
  REQUIRE_THAT(to_seconds(lio.poses_with_timestamps[0].first), WithinAbs(FIRST_SCAN_END, 1e-9));
}

TEST_CASE("Identity registration: same cloud twice -> pose ~= identity", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  feed_static_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10);
  lio.register_scan(cloud, instant_timestamps(cloud.size(), SECOND_SCAN_END));

  REQUIRE(lio.poses_with_timestamps.size() == 2);
  REQUIRE(lio.lidar_state.pose.translation().norm() < 1e-2);
  REQUIRE(lio.lidar_state.pose.so3().log().norm() < 1e-3);
}

TEST_CASE("deskew = false: register_scan still produces a valid pose", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  cfg.deskew = false;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  feed_static_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10);
  lio.register_scan(cloud, instant_timestamps(cloud.size(), SECOND_SCAN_END));

  REQUIRE(lio.poses_with_timestamps.size() == 2);
  REQUIRE(lio.lidar_state.pose.translation().norm() < 1e-2);
  REQUIRE(lio.lidar_state.pose.so3().log().norm() < 1e-3);
}

TEST_CASE("Pure translation: recover +1m in x", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  // Body accel a such that a * DT^2 / 2 = 1m in x  =>  a = 2 m/s^2. Add gravity for
  // the raw IMU value so compensated body accel comes out to (a, 0, 0).
  const Eigen::Vector3d t(1.0, 0.0, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  feed_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, Eigen::Vector3d::Zero());

  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(p - t);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  const auto& pose = lio.lidar_state.pose;
  REQUIRE(approx_equal(pose.translation(), t, 1e-2));
  REQUIRE(pose.so3().log().norm() < 1e-2);
}

TEST_CASE("Rejected ICP update falls back to the IMU-based prior state", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3;
  cfg.preprocess_voxel_size = 0.3;
  cfg.max_pose_delta = 0.0;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  const Eigen::Vector3d t(1.0, 0.0, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  feed_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, Eigen::Vector3d::Zero());

  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(p - 2.0 * t);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  const auto& pose = lio.lidar_state.pose;
  REQUIRE(approx_equal(pose.translation(), t, 5e-2));
  REQUIRE(pose.so3().log().norm() < 5e-2);
}

TEST_CASE("Pure rotation: recover 5 deg yaw", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  // omega * DT = yaw (5 deg) about z  =>  omega = yaw/DT rad/s.
  const double yaw = 5.0 * M_PI / 180.0;
  const Eigen::Vector3d omega(0.0, 0.0, yaw / DT);
  feed_imu(lio,
           FIRST_SCAN_END + 0.05,
           SECOND_SCAN_END - 0.05,
           10,
           {0.0, 0.0, GRAVITY_MAG},
           omega);

  const Sophus::SO3d R = Sophus::SO3d::rotZ(yaw);
  const Sophus::SO3d R_inv = R.inverse();
  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(R_inv * p);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  const auto& pose = lio.lidar_state.pose;
  REQUIRE(approx_equal(pose.so3(), R, 1e-3));
  REQUIRE(pose.translation().norm() < 1e-2);
}

TEST_CASE("Full SE(3): translation + rotation combined", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  // Combined yaw + acceleration
  const double yaw = 3.0 * M_PI / 180.0;
  const Eigen::Vector3d t(0.5, 0.3, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  const Eigen::Vector3d omega(0.0, 0.0, yaw / DT);
  feed_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, omega);

  const Sophus::SE3d T_expected(Sophus::SO3d::rotZ(yaw), t);
  const Sophus::SE3d T_inv = T_expected.inverse();
  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(T_inv * p);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  REQUIRE(approx_equal(lio.lidar_state.pose, T_expected, 1e-2));
}

// ===========================================================================
// Scan preprocessing (Task 44; since Task 91 the only path): a base pass at
// preprocess_voxel_size feeds the map, its regroup at preprocess_voxel_size *
// icp_voxel_multiplier gives the ICP keypoints.
// ===========================================================================

TEST_CASE("Task 44: ICP and map at the same resolution recover Full SE(3)", "[register_scan][task44]") {
  LIO::Config cfg = unitTestConfig();
  cfg.preprocess_voxel_size = 0.3;
  const Sophus::SE3d pose = run_full_se3_case(cfg);

  const Sophus::SE3d T_expected(Sophus::SO3d::rotZ(3.0 * M_PI / 180.0), Eigen::Vector3d(0.5, 0.3, 0.0));
  REQUIRE(approx_equal(pose, T_expected, 1e-2));
}

TEST_CASE("Task 44: a denser base pass (0.1 m) with ICP keypoints at 0.3 m recovers Full SE(3)",
          "[register_scan][task44]") {
  LIO::Config cfg = unitTestConfig();
  cfg.preprocess_voxel_size = 0.1;
  cfg.icp_voxel_multiplier = 3;
  const Sophus::SE3d pose = run_full_se3_case(cfg);

  const Sophus::SE3d T_expected(Sophus::SO3d::rotZ(3.0 * M_PI / 180.0), Eigen::Vector3d(0.5, 0.3, 0.0));
  REQUIRE(approx_equal(pose, T_expected, 1e-2));
}

TEST_CASE("Task 44: ICP coarser than the map's input still registers the same cloud at the identity",
          "[register_scan][task44]") {
  // ICP resolution 0.3 m (icp_voxel_multiplier = 3) on a base pass at 0.1 m: the map receives a much denser input
  // stream than the keypoints.
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3;
  cfg.preprocess_voxel_size = 0.1;
  cfg.icp_voxel_multiplier = 3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  REQUIRE_FALSE(lio.map.empty());
  feed_static_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10);
  lio.register_scan(cloud, instant_timestamps(cloud.size(), SECOND_SCAN_END));

  REQUIRE(lio.lidar_state.pose.translation().norm() < 1e-2);
  REQUIRE(lio.lidar_state.pose.so3().log().norm() < 1e-3);
}

// ===========================================================================
// Noisy variants. The IMU-derived initial guess is perturbed by Gaussian noise;
// ICP has to refine it. Tagged [!mayfail] so a borderline failure surfaces in
// the report without breaking the suite -- drop the tag to make these strict.
// ===========================================================================

TEST_CASE("Noisy: pure translation +1m in x", "[register_scan][!mayfail]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  const Eigen::Vector3d t(1.0, 0.0, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  feed_imu_noisy(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel,
                 Eigen::Vector3d::Zero(), NOISY_ACCEL_STDDEV, NOISY_GYRO_STDDEV, /*seed=*/1u);

  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(p - t);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  const auto& pose = lio.lidar_state.pose;
  CAPTURE(pose.translation().transpose(), pose.so3().log().transpose());
  CHECK(approx_equal(pose.translation(), t, 1e-2));
  CHECK(pose.so3().log().norm() < 1e-2);
}

TEST_CASE("Noisy: pure rotation 5 deg yaw", "[register_scan][!mayfail]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  const double yaw = 5.0 * M_PI / 180.0;
  const Eigen::Vector3d omega(0.0, 0.0, yaw / DT);
  feed_imu_noisy(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10,
                 {0.0, 0.0, GRAVITY_MAG}, omega, NOISY_ACCEL_STDDEV, NOISY_GYRO_STDDEV,
                 /*seed=*/2u);

  const Sophus::SO3d R = Sophus::SO3d::rotZ(yaw);
  const Sophus::SO3d R_inv = R.inverse();
  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(R_inv * p);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  const auto& pose = lio.lidar_state.pose;
  CAPTURE(pose.translation().transpose(), pose.so3().log().transpose());
  CHECK(approx_equal(pose.so3(), R, 1e-3));
  CHECK(pose.translation().norm() < 1e-2);
}

TEST_CASE("Noisy: full SE(3) translation + rotation", "[register_scan][!mayfail]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));

  const double yaw = 3.0 * M_PI / 180.0;
  const Eigen::Vector3d t(0.5, 0.3, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  const Eigen::Vector3d omega(0.0, 0.0, yaw / DT);
  feed_imu_noisy(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, omega,
                 NOISY_ACCEL_STDDEV, NOISY_GYRO_STDDEV, /*seed=*/3u);

  const Sophus::SE3d T_expected(Sophus::SO3d::rotZ(yaw), t);
  const Sophus::SE3d T_inv = T_expected.inverse();
  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(T_inv * p);
  }
  lio.register_scan(cloud2, instant_timestamps(cloud2.size(), SECOND_SCAN_END));

  CAPTURE(lio.lidar_state.pose.translation().transpose(),
          lio.lidar_state.pose.so3().log().transpose());
  CHECK(approx_equal(lio.lidar_state.pose, T_expected, 1e-2));
}

TEST_CASE("register_scan: empty timestamps throws instead of UB", "[register_scan]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3; // o altro valore coerente con lo spacing di make_hollow_cube
  cfg.preprocess_voxel_size = 0.3;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();
  const TimestampVector empty_timestamps;
  REQUIRE_THROWS_AS(lio.register_scan(cloud, empty_timestamps), std::invalid_argument);
}

// ===========================================================================
// Task 34: preprocess()/align_and_update() must be exactly equivalent to
// register_scan() for any single-threaded/synchronous caller -- this is what
// makes splitting register_scan() into two phases (so cio_lio_ros::ThreadedNode
// can run them on separate worker threads for pipelining) behavior-preserving.
// ===========================================================================

TEST_CASE("Task 34: preprocess()+align_and_update() == register_scan() for the first (bootstrap) scan",
          "[register_scan][task34]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3;
  cfg.preprocess_voxel_size = 0.3;
  const auto cloud = make_hollow_cube();
  const auto ts = linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END);

  LIO lio_direct(cfg);
  const Vector3dVector direct_result = lio_direct.register_scan(cloud, ts);

  LIO lio_split(cfg);
  const auto pre = lio_split.preprocess(cloud, ts);
  REQUIRE(pre.bootstrap);
  const Vector3dVector split_result = lio_split.align_and_update(pre);

  REQUIRE(direct_result.size() == split_result.size());
  for (size_t i = 0; i < direct_result.size(); ++i) {
    REQUIRE(approx_equal(direct_result[i], split_result[i], 1e-12));
  }
  REQUIRE(lio_direct.poses_with_timestamps.size() == lio_split.poses_with_timestamps.size());
  REQUIRE(approx_equal(lio_direct.lidar_state.pose, lio_split.lidar_state.pose, 1e-12));
  REQUIRE_THAT(to_seconds(lio_direct.lidar_state.time), WithinAbs(to_seconds(lio_split.lidar_state.time), 1e-9));
  REQUIRE_FALSE(lio_direct.map.empty());
  REQUIRE_FALSE(lio_split.map.empty());
}

TEST_CASE("Task 34: preprocess()+align_and_update() == register_scan() across a steady-state scan",
          "[register_scan][task34]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3;
  cfg.preprocess_voxel_size = 0.3;
  const auto cloud = make_hollow_cube();
  const auto ts1 = linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END);

  const double yaw = 3.0 * M_PI / 180.0;
  const Eigen::Vector3d t(0.5, 0.3, 0.0);
  const Eigen::Vector3d a_body = 2.0 * t / (DT * DT);
  const Eigen::Vector3d imu_accel = a_body + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  const Eigen::Vector3d omega(0.0, 0.0, yaw / DT);
  const Sophus::SE3d T_expected(Sophus::SO3d::rotZ(yaw), t);
  const Sophus::SE3d T_inv = T_expected.inverse();
  Vector3dVector cloud2;
  cloud2.reserve(cloud.size());
  for (const auto& p : cloud) {
    cloud2.emplace_back(T_inv * p);
  }
  const auto ts2 = instant_timestamps(cloud2.size(), SECOND_SCAN_END);

  LIO lio_direct(cfg);
  lio_direct.register_scan(cloud, ts1);
  feed_imu(lio_direct, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, omega);
  const Vector3dVector direct_result = lio_direct.register_scan(cloud2, ts2);

  LIO lio_split(cfg);
  // Task 34's concurrency contract allows preprocess(N+1) concurrently with align_and_update(N) from a
  // different thread -- exercised here on a single thread strictly in scan order (still the mandated
  // sequencing), which is exactly what proves register_scan() == align_and_update(preprocess(...)).
  lio_split.align_and_update(lio_split.preprocess(cloud, ts1));
  feed_imu(lio_split, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, imu_accel, omega);
  const auto pre2 = lio_split.preprocess(cloud2, ts2);
  REQUIRE_FALSE(pre2.bootstrap);
  const Vector3dVector split_result = lio_split.align_and_update(pre2);

  REQUIRE(direct_result.size() == split_result.size());
  for (size_t i = 0; i < direct_result.size(); ++i) {
    REQUIRE(approx_equal(direct_result[i], split_result[i], 1e-12));
  }
  REQUIRE(lio_direct.poses_with_timestamps.size() == lio_split.poses_with_timestamps.size());
  REQUIRE(approx_equal(lio_direct.lidar_state.pose, lio_split.lidar_state.pose, 1e-12));
  REQUIRE(approx_equal(lio_direct.lidar_state.velocity, lio_split.lidar_state.velocity, 1e-12));
  REQUIRE_THAT(to_seconds(lio_direct.lidar_state.time), WithinAbs(to_seconds(lio_split.lidar_state.time), 1e-9));
}

namespace {
// Task 80: three scans of the same cube, the first entering the map at first_map_pose (if set); checks that the
// override is consumed by every scan.
std::vector<Sophus::SE3d> run_map_override_case(const std::optional<Sophus::SE3d>& first_map_pose) {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  // ICP keypoints at 0.5 m; the base pass at 0.05 m gives the map every point of the 0.1 m cube.
  cfg.preprocess_voxel_size = 0.05;
  cfg.icp_voxel_multiplier = 10;
  cfg.map_min_scans = 1;
  cfg.max_num_threads = 1;  // deterministic reductions, for the bit-for-bit comparison
  LIO lio(cfg);
  // Dense faces (several points per cell, as in the gravity tests), so that every cell has a plane model.
  const auto cloud = make_hollow_cube(0.1, 5.25);
  std::vector<Sophus::SE3d> poses;
  lio.map_pose_override = first_map_pose;
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  REQUIRE_FALSE(lio.map_pose_override.has_value());
  poses.push_back(lio.lidar_state.pose);
  for (int scan = 1; scan <= 2; ++scan) {
    const double end = FIRST_SCAN_END + scan * DT;
    feed_static_imu(lio, end - DT + 0.05, end - 0.05, 10);
    lio.register_scan(cloud, instant_timestamps(cloud.size(), end));
    REQUIRE_FALSE(lio.map_pose_override.has_value());
    poses.push_back(lio.lidar_state.pose);
  }
  return poses;
}

} // namespace

TEST_CASE("Task 80: map_pose_override empty or equal to the estimate changes nothing", "[register_scan][task80]") {
  // The first scan's estimate is the initial pose (identity), known in advance: overriding with it is bit-identical.
  const auto plain = run_map_override_case(std::nullopt);
  const auto same_first = run_map_override_case(Sophus::SE3d{});
  for (size_t i = 0; i < plain.size(); ++i) {
    REQUIRE(plain[i].matrix() == same_first[i].matrix());
  }
}

TEST_CASE("Task 80: the map follows map_pose_override and the estimate follows the map", "[register_scan][task80]") {
  // The first scan enters the map a few cm and 1 deg in yaw from where the LIO puts it (well inside the ICP's basin,
  // the robust kernel included): its own pose stays at the origin, the next scans of the same cube register to the
  // shifted map.
  const Sophus::SE3d shifted(Sophus::SO3d::rotZ(1.0 * M_PI / 180.0), Eigen::Vector3d(0.05, -0.03, 0.02));
  const auto poses = run_map_override_case(shifted);
  REQUIRE(approx_equal(poses[0], Sophus::SE3d{}, 1e-12));
  INFO("third scan " << poses[2].translation().transpose() << " | " << poses[2].so3().log().transpose());
  REQUIRE(approx_equal(poses[2].translation(), shifted.translation(), 5e-3));
  REQUIRE((poses[2].so3().inverse() * shifted.so3()).log().norm() < 1e-3);
}

namespace {
// Task 83: the largest number of scans a cell holding a point of `cloud` (placed at the identity) has received.
int max_scan_count(LIO& lio, const Vector3dVector& cloud) {
  auto accessor = lio.map.create_const_accessor();
  int largest = 0;
  for (const Eigen::Vector3d& point : cloud) {
    double distance = 0.0;
    const auto* cell = lio.map.get_closest_cell(accessor, point, distance);
    if (cell != nullptr) {
      largest = std::max(largest, cell->scanCount());
    }
  }
  return largest;
}

// Task 83: `scans` scans of the static cube under a constant body acceleration along x, with a map that never offers
// a correspondence (cells never active), so that every pose is the IMU prediction. Returns the final velocity, the
// final position in `position`.
Eigen::Vector3d run_acceleration_case(double acceleration, int scans, Eigen::Vector3d& position) {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  cfg.preprocess_voxel_size = 0.5;
  cfg.map_min_scans = 1000;
  cfg.max_num_threads = 1;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube(0.1, 5.25);
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  constexpr double scan_dt = 0.1;
  for (int scan = 1; scan <= scans; ++scan) {
    const double end = FIRST_SCAN_END + scan * scan_dt;
    feed_imu(lio, end - scan_dt + 0.01, end - 0.01, 9, {acceleration, 0.0, GRAVITY_MAG}, Eigen::Vector3d::Zero());
    lio.register_scan(cloud, instant_timestamps(cloud.size(), end));
  }
  position = lio.lidar_state.pose.translation();
  return lio.lidar_state.velocity;
}
} // namespace

TEST_CASE("Task 83: the viewpoint gate lets a scan into the map only after enough motion or rotation",
          "[register_scan][task83]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  // ICP keypoints at 0.5 m; the base pass at 0.05 m gives the map every point of the 0.1 m cube.
  cfg.preprocess_voxel_size = 0.05;
  cfg.icp_voxel_multiplier = 10;
  cfg.map_min_scans = 1;
  cfg.max_num_threads = 1;
  cfg.map_update_min_translation = 0.1;
  cfg.map_update_min_rotation = 2.0;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube(0.1, 5.25);
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  REQUIRE(lio.last_scan_mapped);
  REQUIRE(max_scan_count(lio, cloud) == 1);
  // Map poses (set through the Task 80 override, so the gate sees exactly these) and whether each scan enters:
  // distances and angles are from the last scan that entered.
  const double degree = M_PI / 180.0;
  const std::vector<std::pair<Sophus::SE3d, bool>> steps = {
      {Sophus::SE3d(Sophus::SO3d(), Eigen::Vector3d(0.05, 0.0, 0.0)), false},                    // 5 cm
      {Sophus::SE3d(Sophus::SO3d(), Eigen::Vector3d(0.12, 0.0, 0.0)), true},                     // 12 cm
      {Sophus::SE3d(Sophus::SO3d(), Eigen::Vector3d(0.20, 0.0, 0.0)), false},                    // 8 cm
      {Sophus::SE3d(Sophus::SO3d::rotZ(3.0 * degree), Eigen::Vector3d(0.12, 0.0, 0.0)), true},   // 3 deg
      {Sophus::SE3d(Sophus::SO3d::rotZ(4.0 * degree), Eigen::Vector3d(0.12, 0.0, 0.0)), false},  // 1 deg
  };
  int mapped = 1;
  for (size_t i = 0; i < steps.size(); ++i) {
    const double end = FIRST_SCAN_END + static_cast<double>(i + 1) * DT;
    feed_static_imu(lio, end - DT + 0.05, end - 0.05, 10);
    lio.map_pose_override = steps[i].first;
    lio.register_scan(cloud, instant_timestamps(cloud.size(), end));
    INFO("step " << i);
    REQUIRE(lio.last_scan_mapped == steps[i].second);
    mapped += steps[i].second ? 1 : 0;
    REQUIRE(max_scan_count(lio, cloud) == mapped);
  }
}

TEST_CASE("Task 83: with the gate off every registered scan enters the map", "[register_scan][task83]") {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  // ICP keypoints at 0.5 m; the base pass at 0.05 m gives the map every point of the 0.1 m cube.
  cfg.preprocess_voxel_size = 0.05;
  cfg.icp_voxel_multiplier = 10;
  cfg.map_min_scans = 1;
  cfg.max_num_threads = 1;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube(0.1, 5.25);
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  for (int scan = 1; scan <= 3; ++scan) {
    const double end = FIRST_SCAN_END + scan * DT;
    feed_static_imu(lio, end - DT + 0.05, end - 0.05, 10);
    lio.register_scan(cloud, instant_timestamps(cloud.size(), end));
    REQUIRE(lio.last_scan_mapped);
    REQUIRE(max_scan_count(lio, cloud) == scan + 1);
  }
}

TEST_CASE("Task 83: without ICP corrections the end-of-interval velocity follows the whole acceleration",
          "[register_scan][task83]") {
  // 1 m/s^2 from rest for 1 s (10 scans): the IMU alone gives v = 1 m/s and x = 0.5 m. (Restarting each interval
  // from the mean velocity, the convention removed in Task 91, gave only v = 0.5 m/s and x = 0.275 m.)
  Eigen::Vector3d position;
  const Eigen::Vector3d velocity = run_acceleration_case(1.0, 10, position);
  REQUIRE(approx_equal(velocity, Eigen::Vector3d(1.0, 0.0, 0.0), 1e-9));
  REQUIRE(approx_equal(position, Eigen::Vector3d(0.5, 0.0, 0.0), 1e-9));
  // Without acceleration the platform stays at rest.
  const Eigen::Vector3d still = run_acceleration_case(0.0, 5, position);
  REQUIRE(approx_equal(still, Eigen::Vector3d::Zero(), 1e-12));
  REQUIRE(approx_equal(position, Eigen::Vector3d::Zero(), 1e-12));
}

namespace {
// Task 87: the state velocity after the second scan of the static cube, the IMU accelerating along x at 1 m/s^2 for
// the interval. With map_active the cube's cells hold the pose (the registration corrects the IMU prediction);
// without, no cell is ever a correspondence and the pose is the IMU prediction.
Eigen::Vector3d second_scan_velocity(bool map_active, double gain) {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  cfg.preprocess_voxel_size = 0.05;
  cfg.icp_voxel_multiplier = 10;
  cfg.map_min_scans = map_active ? 1 : 1000;
  cfg.max_num_threads = 1;
  cfg.velocity_filter_gain = gain;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube(0.1, 5.25);
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  constexpr double scan_dt = 0.1;
  const double end = FIRST_SCAN_END + scan_dt;
  feed_imu(lio, end - scan_dt + 0.01, end - 0.01, 9, {1.0, 0.0, GRAVITY_MAG}, Eigen::Vector3d::Zero());
  lio.register_scan(cloud, instant_timestamps(cloud.size(), end));
  return lio.lidar_state.velocity;
}
} // namespace

TEST_CASE("Task 87: the velocity filter blends the registered velocity with the IMU prediction",
          "[register_scan][task87]") {
  // Without corrections the registered velocity is the IMU prediction itself.
  const Eigen::Vector3d imu = second_scan_velocity(false, 1.0);
  const Eigen::Vector3d registered = second_scan_velocity(true, 1.0);
  REQUIRE((imu - registered).norm() > 0.02);
  // Same history up to this scan, so the same prediction and the same registered pose in every run.
  REQUIRE(approx_equal(second_scan_velocity(true, 0.5), imu + 0.5 * (registered - imu), 1e-9));
  REQUIRE(approx_equal(second_scan_velocity(true, 0.0), imu, 1e-9));
  // Where the registration agrees with the IMU the filter changes nothing.
  REQUIRE(approx_equal(second_scan_velocity(false, 0.3), imu, 1e-12));
}

namespace {
// Task 97: the pose after the second scan of the cube, the sensor moved by `motion` while the IMU says it stood still,
// with the standard map_min_scans (the first scan's cells are still young). `iterations` receives the ICP iterations.
Sophus::SE3d young_fallback_case(bool fallback, const Sophus::SE3d& motion, int& iterations) {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  cfg.preprocess_voxel_size = 0.05;
  cfg.icp_voxel_multiplier = 10;
  cfg.map_min_scans = 5;
  cfg.max_num_threads = 1;
  cfg.map_young_cell_fallback = fallback;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube(0.1, 5.25);
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
  feed_static_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10);
  const Sophus::SE3d inverse = motion.inverse();
  Vector3dVector moved;
  moved.reserve(cloud.size());
  for (const auto& point : cloud) {
    moved.emplace_back(inverse * point);
  }
  lio.register_scan(moved, instant_timestamps(moved.size(), SECOND_SCAN_END));
  iterations = -1;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  if (lio.last_debug_info) {
    iterations = static_cast<int>(lio.last_debug_info->icp_iterations);
  }
#endif
  return lio.lidar_state.pose;
}
} // namespace

TEST_CASE("Task 97: with no active cell the ICP registers against the young cells", "[register_scan][task97]") {
  const Sophus::SE3d motion(Sophus::SO3d::rotZ(1.0 * M_PI / 180.0), Eigen::Vector3d(0.08, -0.04, 0.02));
  int iterations = 0;
  // Without the fallback the first scan's cells (one scan, map_min_scans 5) offer nothing: the IMU prediction stays.
  const Sophus::SE3d kept = young_fallback_case(false, motion, iterations);
  REQUIRE(approx_equal(kept, Sophus::SE3d{}, 1e-9));
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  REQUIRE(iterations == 1);
#endif
  // With it the scan registers to the young cells and the pose follows the motion.
  const Sophus::SE3d registered = young_fallback_case(true, motion, iterations);
  INFO("registered " << registered.translation().transpose() << " | " << registered.so3().log().transpose());
  REQUIRE(approx_equal(registered.translation(), motion.translation(), 5e-3));
  REQUIRE((registered.so3().inverse() * motion.so3()).log().norm() < 1e-3);
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  REQUIRE(iterations > 1);
#endif
}

namespace {
// Task 93: the cube scene of the Task 97 case (the sensor moved, the IMU at rest), one scan at a time, so that two
// LIO can be run interleaved. map_min_scans 1: the first scan's cells are active and the ICP follows the motion;
// 1000: they never are and the pose stays the IMU prediction.
LIO::Config two_instances_config(int map_min_scans, int threads) {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.5;
  cfg.preprocess_voxel_size = 0.05;
  cfg.icp_voxel_multiplier = 10;
  cfg.map_min_scans = map_min_scans;
  cfg.max_num_threads = threads;
  return cfg;
}

void two_instances_scan(LIO& lio, int scan) {
  const auto cloud = make_hollow_cube(0.1, 5.25);
  if (scan == 0) {
    lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
    return;
  }
  const double end = FIRST_SCAN_END + scan * DT;
  feed_static_imu(lio, end - DT + 0.05, end - 0.05, 10);
  const Sophus::SE3d motion(Sophus::SO3d::rotZ(0.5 * scan * M_PI / 180.0), Eigen::Vector3d(0.04, -0.02, 0.01) * scan);
  const Sophus::SE3d inverse = motion.inverse();
  Vector3dVector moved;
  moved.reserve(cloud.size());
  for (const auto& point : cloud) {
    moved.emplace_back(inverse * point);
  }
  lio.register_scan(moved, instant_timestamps(moved.size(), end));
}

std::vector<Sophus::SE3d> two_instances_alone(int map_min_scans, int scans) {
  LIO lio(two_instances_config(map_min_scans, 1));
  std::vector<Sophus::SE3d> poses;
  for (int scan = 0; scan < scans; ++scan) {
    two_instances_scan(lio, scan);
    poses.push_back(lio.lidar_state.pose);
  }
  return poses;
}
} // namespace

TEST_CASE("Task 93: two LIO in one process keep their own cell configuration and thread count",
          "[register_scan][task93]") {
  constexpr int SCANS = 4;
  const auto registered_alone = two_instances_alone(1, SCANS);
  const auto predicted_alone = two_instances_alone(1000, SCANS);
  // The two configurations do behave differently on this scene.
  REQUIRE((registered_alone.back().translation() - predicted_alone.back().translation()).norm() > 0.05);
  // Both alive, the second created last (before Task 93 its cell configuration was the one every instance used),
  // run scan by scan in turn: each gives the poses it gives alone, bit for bit.
  LIO registered(two_instances_config(1, 1));
  LIO predicted(two_instances_config(1000, 3));
  for (int scan = 0; scan < SCANS; ++scan) {
    two_instances_scan(registered, scan);
    two_instances_scan(predicted, scan);
    INFO("scan " << scan);
    REQUIRE(registered.lidar_state.pose.matrix() == registered_alone[static_cast<std::size_t>(scan)].matrix());
    REQUIRE(predicted.lidar_state.pose.matrix() == predicted_alone[static_cast<std::size_t>(scan)].matrix());
  }
  REQUIRE(registered.map.cellConfig().map_min_scans == 1);
  REQUIRE(predicted.map.cellConfig().map_min_scans == 1000);
  REQUIRE(registered.threadCount() == 1);
  REQUIRE(predicted.threadCount() == 3);
}

TEST_CASE("Task 97: young cells have a model only with the fallback, and never count as active",
          "[register_scan][task97]") {
  for (const bool fallback : {false, true}) {
    LIO::Config cfg = unitTestConfig();
    cfg.voxel_size = 0.5;
    cfg.preprocess_voxel_size = 0.05;
    cfg.icp_voxel_multiplier = 10;
    cfg.map_min_scans = 5;
    cfg.max_num_threads = 1;
    cfg.map_young_cell_fallback = fallback;
    LIO lio(cfg);
    const auto cloud = make_hollow_cube(0.1, 5.25);
    lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, FIRST_SCAN_END));
    auto accessor = lio.map.create_const_accessor();
    double distance = 0.0;
    const Eigen::Vector3d face_point(5.25, 0.0, 0.0);
    INFO("fallback " << fallback);
    // Active only: nothing, with or without the fallback.
    REQUIRE(lio.map.get_closest_cell(accessor, face_point, distance) == nullptr);
    const auto* young =
        lio.map.get_closest_cell(accessor, face_point, distance, cio_lio::map::CellSelection::ACTIVE_OR_YOUNG);
    if (fallback) {
      REQUIRE(young != nullptr);
      REQUIRE_FALSE(young->isActive());
      REQUIRE(young->isYoungUsable());
    } else {
      REQUIRE(young == nullptr);
    }
  }
}

namespace {
// Task 95: three scans of the cube (bootstrap, a move, a further move), with the IMU of each interval fed before the
// scan that closes it.
struct PipelineScene {
  Vector3dVector first;
  Vector3dVector second;
  Vector3dVector third;
  Eigen::Vector3d imu_accel;
  Eigen::Vector3d omega;
};

PipelineScene make_pipeline_scene() {
  const double yaw = 3.0 * M_PI / 180.0;
  const Eigen::Vector3d t(0.5, 0.3, 0.0);
  const Sophus::SE3d second_pose(Sophus::SO3d::rotZ(yaw), t);
  // Constant velocity from the second scan on: the third pose repeats the step.
  const Sophus::SE3d third_pose = second_pose * second_pose;
  PipelineScene scene;
  scene.first = make_hollow_cube();
  scene.imu_accel = 2.0 * t / (DT * DT) + Eigen::Vector3d{0.0, 0.0, GRAVITY_MAG};
  scene.omega = Eigen::Vector3d(0.0, 0.0, yaw / DT);
  for (const auto& p : scene.first) {
    scene.second.emplace_back(second_pose.inverse() * p);
    scene.third.emplace_back(third_pose.inverse() * p);
  }
  return scene;
}

LIO::Config pipeline_config() {
  LIO::Config cfg = unitTestConfig();
  cfg.voxel_size = 0.3;
  cfg.preprocess_voxel_size = 0.3;
  return cfg;
}

constexpr double THIRD_SCAN_END = SECOND_SCAN_END + DT;
} // namespace

TEST_CASE("Task 95: preprocess() of the next scan on another thread waits for the commit and matches register_scan()",
          "[register_scan][task95]") {
  const PipelineScene scene = make_pipeline_scene();
  const auto ts1 = linspace_timestamps(scene.first.size(), 0.0, FIRST_SCAN_END);
  const auto ts2 = instant_timestamps(scene.second.size(), SECOND_SCAN_END);
  const auto ts3 = instant_timestamps(scene.third.size(), THIRD_SCAN_END);

  LIO direct(pipeline_config());
  direct.register_scan(scene.first, ts1);
  feed_imu(direct, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, scene.imu_accel, scene.omega);
  direct.register_scan(scene.second, ts2);
  feed_imu(direct, SECOND_SCAN_END + 0.05, THIRD_SCAN_END - 0.05, 10, {0.0, 0.0, GRAVITY_MAG}, scene.omega);
  direct.register_scan(scene.third, ts3);

  // The node's order: the IMU of the third interval and the third preprocess() come while the second scan is not
  // aligned yet.
  LIO pipelined(pipeline_config());
  pipelined.align_and_update(pipelined.preprocess(scene.first, ts1));
  feed_imu(pipelined, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, scene.imu_accel, scene.omega);
  const auto pre2 = pipelined.preprocess(scene.second, ts2);
  feed_imu(pipelined, SECOND_SCAN_END + 0.05, THIRD_SCAN_END - 0.05, 10, {0.0, 0.0, GRAVITY_MAG}, scene.omega);
  std::atomic<bool> third_ready{false};
  LIO::PreprocessedFrame pre3;
  std::thread preprocess_thread([&] {
    pre3 = pipelined.preprocess(scene.third, ts3);
    third_ready = true;
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  // Still waiting: the second scan has not committed its state.
  REQUIRE_FALSE(third_ready.load());
  pipelined.align_and_update(pre2);
  preprocess_thread.join();
  REQUIRE(third_ready.load());
  pipelined.align_and_update(pre3);

  REQUIRE(pipelined.lidar_state.pose.matrix() == direct.lidar_state.pose.matrix());
  REQUIRE(pipelined.lidar_state.velocity == direct.lidar_state.velocity);
  REQUIRE(pipelined.poses_with_timestamps.size() == direct.poses_with_timestamps.size());
}

TEST_CASE("Task 95: a stop request ends the wait of preprocess() with PreprocessCancelled", "[register_scan][task95]") {
  const PipelineScene scene = make_pipeline_scene();
  LIO lio(pipeline_config());
  lio.register_scan(scene.first, linspace_timestamps(scene.first.size(), 0.0, FIRST_SCAN_END));
  feed_imu(lio, FIRST_SCAN_END + 0.05, SECOND_SCAN_END - 0.05, 10, scene.imu_accel, scene.omega);
  const auto pre2 = lio.preprocess(scene.second, instant_timestamps(scene.second.size(), SECOND_SCAN_END));
  std::atomic<bool> cancelled{false};
  std::jthread waiting([&](const std::stop_token& stop) {
    try {
      lio.preprocess(scene.third, instant_timestamps(scene.third.size(), THIRD_SCAN_END), stop);
    } catch (const cio_lio::core::PreprocessCancelled&) {
      cancelled = true;
    }
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  waiting.request_stop();
  waiting.join();
  REQUIRE(cancelled.load());
  // The frame handed over before the stop is still aligned normally.
  lio.align_and_update(pre2);
  REQUIRE_THAT(to_seconds(lio.lidar_state.time), WithinAbs(SECOND_SCAN_END, 1e-9));
}

TEST_CASE("LiDAR hardening: out-of-order and artificially close scans are rejected cleanly", "[register_scan][hardening]") {
  LIO::Config cfg = unitTestConfig();
  cfg.min_lidar_dt = 0.02;
  LIO lio(cfg);
  const auto cloud = make_hollow_cube();

  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, 0.1));
  REQUIRE(lio.poses_with_timestamps.size() == 1);

  // Duplicate / out-of-order timestamp
  REQUIRE_THROWS_AS(lio.register_scan(cloud, instant_timestamps(cloud.size(), 0.05)), std::invalid_argument);
  REQUIRE_THROWS_AS(lio.register_scan(cloud, instant_timestamps(cloud.size(), 0.1)), std::invalid_argument);

  // Artificially close timestamp (0.001 s < min_lidar_dt=0.02 s)
  REQUIRE_THROWS_AS(lio.register_scan(cloud, instant_timestamps(cloud.size(), 0.101)), std::invalid_argument);
  REQUIRE(lio.poses_with_timestamps.size() == 1);

  // Valid scan after >= 0.02 s succeeds
  lio.register_scan(cloud, instant_timestamps(cloud.size(), 0.2));
  REQUIRE(lio.poses_with_timestamps.size() == 2);
}

TEST_CASE("LIO::reset restores clean initial state", "[register_scan][reset]") {
  LIO lio(unitTestConfig());
  const auto cloud = make_hollow_cube();
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, 0.1));
  REQUIRE_FALSE(lio.map.empty());
  REQUIRE(lio.poses_with_timestamps.size() == 1);

  lio.reset();
  REQUIRE(lio.map.empty());
  REQUIRE(lio.poses_with_timestamps.empty());
  REQUIRE(lio.lidar_state.time == Nsec{0});
  REQUIRE(lio.imu_state.time == Nsec{0});

  // Can register again from a fresh timestamp sequence (even starting earlier than before reset)
  lio.register_scan(cloud, linspace_timestamps(cloud.size(), 0.0, 0.05));
  REQUIRE_FALSE(lio.map.empty());
  REQUIRE(lio.poses_with_timestamps.size() == 1);
  REQUIRE_THAT(to_seconds(lio.lidar_state.time), WithinAbs(0.05, 1e-9));
}
