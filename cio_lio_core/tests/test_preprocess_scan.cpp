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
#include "cio_lio_core/preprocess_scan.hpp"
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <limits>

using cio_lio::core::clip_scan;
using cio_lio::core::effective_scan_voxel_size;
using cio_lio::core::LIO;
using cio_lio::core::Nsec;
using cio_lio::core::TimestampVector;
using cio_lio::core::Vector3dVector;

using cio_lio::tests::unitTestConfig;

namespace {
LIO::Config default_config() {
  LIO::Config cfg = unitTestConfig();
  cfg.min_range = 0.5;
  cfg.max_range = 50.0;
  cfg.voxel_size = 0.5;
  cfg.deskew = true;
  return cfg;
}
} // namespace

TEST_CASE("clip_scan: keeps the points within the min/max range", "[preprocess_scan]") {
  LIO::Config cfg = default_config();

  Vector3dVector frame = {
      {0.1, 0.0, 0.0}, {0.4, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {49.0, 0.0, 0.0}, {100.0, 0.0, 0.0},
  };

  const auto clipped = clip_scan(frame, cfg);
  REQUIRE(clipped.size() == 3);
  for (const auto& p : clipped) {
    const double r = p.norm();
    REQUIRE(r > cfg.min_range);
    REQUIRE(r < cfg.max_range);
  }
}

TEST_CASE("clip_scan (timestamped overload): keeps timestamps in lockstep with kept points",
          "[preprocess_scan]") {
  LIO::Config cfg = default_config();

  Vector3dVector frame = {{0.1, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {100.0, 0.0, 0.0}};
  TimestampVector timestamps = {Nsec(0), Nsec(1), Nsec(2), Nsec(3)};

  const auto [clipped_points, clipped_timestamps] = clip_scan(frame, timestamps, cfg);
  REQUIRE(clipped_points.size() == 2);
  REQUIRE(clipped_timestamps.size() == 2);
  REQUIRE(clipped_timestamps[0] == Nsec(1));
  REQUIRE(clipped_timestamps[1] == Nsec(2));
}

// Task 38: clip_scan was changed from a norm()+sqrt() comparison to a squaredNorm() comparison against
// precomputed squared thresholds -- mathematically equivalent for non-negative min_range/max_range, but
// worth a dedicated boundary check (points placed right at, and epsilon on either side of, both
// thresholds) to confirm the inclusion/exclusion decision didn't shift at the edges.
TEST_CASE("clip_scan: squaredNorm reformulation preserves the exact min/max range boundary", "[preprocess_scan][task38]") {
  LIO::Config cfg = default_config(); // min_range = 0.5, max_range = 50.0
  const double eps = 1e-9;

  Vector3dVector frame = {
      {cfg.min_range, 0.0, 0.0},          // exactly at min_range -> excluded (strict >)
      {cfg.min_range + eps, 0.0, 0.0},    // just inside -> included
      {cfg.min_range - eps, 0.0, 0.0},    // just outside -> excluded
      {cfg.max_range, 0.0, 0.0},          // exactly at max_range -> excluded (strict <)
      {cfg.max_range - eps, 0.0, 0.0},    // just inside -> included
      {cfg.max_range + eps, 0.0, 0.0},    // just outside -> excluded
  };

  const auto clipped = clip_scan(frame, cfg);
  REQUIRE(clipped.size() == 2);
  for (const auto& p : clipped) {
    const double r = p.norm();
    REQUIRE(r > cfg.min_range);
    REQUIRE(r < cfg.max_range);
  }
}

TEST_CASE("effective_scan_voxel_size: the ICP resolution is preprocess_voxel_size * icp_voxel_multiplier",
          "[effective_scan_voxel_size]") {
  LIO::Config cfg = default_config();
  cfg.preprocess_voxel_size = 0.25;
  cfg.icp_voxel_multiplier = 4;

  REQUIRE(effective_scan_voxel_size(cfg) == Catch::Approx(1.0));
}

TEST_CASE("clip_scan: rejects NaN and Inf points in both overloads", "[preprocess_scan]") {
  LIO::Config cfg = default_config();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  Vector3dVector frame = {
      {nan, 1.0, 1.0}, {1.0, inf, 1.0}, {1.0, 1.0, -inf}, {2.0, 0.0, 0.0}, {0.1, 0.0, 0.0},
  };
  TimestampVector timestamps = {Nsec(1), Nsec(2), Nsec(3), Nsec(4), Nsec(5)};

  const auto clipped = clip_scan(frame, cfg);
  REQUIRE(clipped.size() == 1);
  REQUIRE(clipped[0].x() == Catch::Approx(2.0));

  const auto [clipped_ts_pts, clipped_ts] = clip_scan(frame, timestamps, cfg);
  REQUIRE(clipped_ts_pts.size() == 1);
  REQUIRE(clipped_ts.size() == 1);
  REQUIRE(clipped_ts[0] == Nsec(4));
}
