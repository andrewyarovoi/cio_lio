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

#include "cio_lio_ros/utils/point_cloud_read.hpp"
// stl
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace {
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;

size_t fieldSize(uint8_t datatype) {
  switch (datatype) {
  case PointField::UINT32:
  case PointField::FLOAT32:
    return 4;
  case PointField::FLOAT64:
    return 8;
  default:
    return 0;
  }
}

struct XYZOffsets {
  size_t x = 0;
  size_t y = 0;
  size_t z = 0;
};

XYZOffsets findXYZOffsets(const PointCloud2& msg) {
  bool has_x = false, has_y = false, has_z = false;
  XYZOffsets offsets;
  for (const PointField& field : msg.fields) {
    if (field.count == 0U || field.datatype != PointField::FLOAT32) {
      continue;
    }
    if (field.name == "x") {
      offsets.x = field.offset;
      has_x = true;
    } else if (field.name == "y") {
      offsets.y = field.offset;
      has_y = true;
    } else if (field.name == "z") {
      offsets.z = field.offset;
      has_z = true;
    }
  }
  if (!has_x || !has_y || !has_z) {
    throw std::invalid_argument("Point cloud must contain FLOAT32 x, y, z fields");
  }
  if (offsets.x + sizeof(float) > msg.point_step || offsets.y + sizeof(float) > msg.point_step ||
      offsets.z + sizeof(float) > msg.point_step) {
    throw std::invalid_argument("Point cloud x, y, z field offsets exceed point_step");
  }
  return offsets;
}

size_t validateCloudLayout(const PointCloud2::ConstSharedPtr& msg) {
  if (!msg) {
    throw std::invalid_argument("Received null PointCloud2 message");
  }
  const size_t point_count = static_cast<size_t>(msg->height) * static_cast<size_t>(msg->width);
  if (point_count == 0) {
    return 0;
  }
  if (msg->point_step == 0) {
    throw std::invalid_argument("Point cloud has zero point_step");
  }
  if (msg->data.size() < point_count * static_cast<size_t>(msg->point_step)) {
    throw std::invalid_argument("Point cloud data buffer is smaller than width * height * point_step");
  }
  return point_count;
}
} // namespace

namespace cio_lio::ros::utils {
using Vector3dVector = std::vector<Eigen::Vector3d>;

Vector3dVector point_cloud2_to_eigen(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg, double min_range) {
  const size_t point_count = validateCloudLayout(msg);
  Vector3dVector points;
  if (point_count == 0) {
    return points;
  }
  const XYZOffsets offsets = findXYZOffsets(*msg);
  const double min_range_sq = (min_range > 0.0) ? min_range * min_range : 0.0;
  const size_t step = msg->point_step;
  const uint8_t* data = msg->data.data();

  points.reserve(point_count);
  for (size_t i = 0; i < point_count; ++i, data += step) {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    std::memcpy(&x, data + offsets.x, sizeof(float));
    std::memcpy(&y, data + offsets.y, sizeof(float));
    std::memcpy(&z, data + offsets.z, sizeof(float));
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    const double dx = static_cast<double>(x);
    const double dy = static_cast<double>(y);
    const double dz = static_cast<double>(z);
    if (min_range_sq > 0.0 && (dx * dx + dy * dy + dz * dz) < min_range_sq) {
      continue;
    }
    points.emplace_back(dx, dy, dz);
  }
  return points;
}

std::tuple<Vector3dVector, std::vector<double>>
point_cloud2_to_eigen_with_timestamps(const PointCloud2::ConstSharedPtr& msg, double min_range) {
  const size_t point_count = validateCloudLayout(msg);
  Vector3dVector points;
  std::vector<double> raw_timestamps;
  if (point_count == 0) {
    return {points, raw_timestamps};
  }
  const XYZOffsets offsets = findXYZOffsets(*msg);

  const PointField* timestamp_field = nullptr;
  for (const PointField& field : msg->fields) {
    if ((field.name == "t" || field.name == "timestamp" || field.name == "time" || field.name == "stamps") &&
        field.count != 0U) {
      timestamp_field = &field;
      break;
    }
  }
  if (timestamp_field == nullptr) {
    throw std::invalid_argument("Point cloud needs timestamps for deskewing");
  }
  const size_t t_size = fieldSize(timestamp_field->datatype);
  if (t_size == 0) {
    throw std::invalid_argument("Unsupported timestamp field datatype. Please open an issue.");
  }
  const size_t t_offset = timestamp_field->offset;
  if (t_offset + t_size > msg->point_step) {
    throw std::invalid_argument("Point cloud timestamp field offset exceeds point_step");
  }

  const double min_range_sq = (min_range > 0.0) ? min_range * min_range : 0.0;
  const size_t step = msg->point_step;
  const uint8_t* data = msg->data.data();

  points.reserve(point_count);
  raw_timestamps.reserve(point_count);

  auto extract_points_and_timestamps = [&](auto type_tag) {
    using TimeT = decltype(type_tag);
    for (size_t i = 0; i < point_count; ++i, data += step) {
      float x = 0.0f, y = 0.0f, z = 0.0f;
      std::memcpy(&x, data + offsets.x, sizeof(float));
      std::memcpy(&y, data + offsets.y, sizeof(float));
      std::memcpy(&z, data + offsets.z, sizeof(float));
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const double dx = static_cast<double>(x);
      const double dy = static_cast<double>(y);
      const double dz = static_cast<double>(z);
      if (min_range_sq > 0.0 && (dx * dx + dy * dy + dz * dz) < min_range_sq) {
        continue;
      }
      TimeT raw_t{};
      std::memcpy(&raw_t, data + t_offset, sizeof(TimeT));
      const double t_val = static_cast<double>(raw_t);
      if (!std::isfinite(t_val)) {
        continue;
      }
      points.emplace_back(dx, dy, dz);
      raw_timestamps.emplace_back(t_val);
    }
  };

  switch (timestamp_field->datatype) {
  case PointField::UINT32:
    extract_points_and_timestamps(uint32_t{});
    break;
  case PointField::FLOAT32:
    extract_points_and_timestamps(float{});
    break;
  case PointField::FLOAT64:
    extract_points_and_timestamps(double{});
    break;
  default:
    throw std::invalid_argument("Unsupported timestamp field datatype. Please open an issue.");
  }

  return {points, raw_timestamps};
}
} // namespace cio_lio::ros::utils
