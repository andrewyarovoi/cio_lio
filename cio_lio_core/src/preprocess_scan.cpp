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

#include "cio_lio_core/preprocess_scan.hpp"
#include <algorithm>

namespace cio_lio::core {

Vector3dVector clip_scan(const Vector3dVector& frame, const LIO::Config& config) {
  Vector3dVector clipped_frame;
  clipped_frame.reserve(frame.size());
  // Task 38: min_range/max_range are non-negative metric thresholds, so comparing squaredNorm()
  // against precomputed squared thresholds gives the exact same inclusion decision as norm()
  // against the thresholds themselves, without a sqrt() per point.
  const double min_range_sq = config.min_range * config.min_range;
  const double max_range_sq = config.max_range * config.max_range;
  std::for_each(frame.cbegin(), frame.cend(), [&](const auto& point) {
    if (!point.allFinite()) {
      return;
    }
    const double point_range_sq = point.squaredNorm();
    if (point_range_sq > min_range_sq && point_range_sq < max_range_sq) {
      clipped_frame.emplace_back(point);
    }
  });
  return clipped_frame;
}

std::pair<Vector3dVector, TimestampVector> clip_scan(const Vector3dVector& frame,
                                                      const TimestampVector& timestamps,
                                                      const LIO::Config& config) {
  Vector3dVector clipped_points;
  TimestampVector clipped_timestamps;
  clipped_points.reserve(frame.size());
  clipped_timestamps.reserve(frame.size());
  const double min_range_sq = config.min_range * config.min_range;
  const double max_range_sq = config.max_range * config.max_range;
  for (size_t i = 0; i < frame.size(); ++i) {
    const auto& point = frame[i];
    if (!point.allFinite()) {
      continue;
    }
    const double point_range_sq = point.squaredNorm();
    if (point_range_sq > min_range_sq && point_range_sq < max_range_sq) {
      clipped_points.emplace_back(point);
      clipped_timestamps.emplace_back(timestamps[i]);
    }
  }
  return {std::move(clipped_points), std::move(clipped_timestamps)};
}

} // namespace cio_lio::core
