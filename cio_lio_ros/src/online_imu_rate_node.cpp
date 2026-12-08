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

#include "cio_lio_ros/base_node.hpp"
#include "cio_lio_core/process_timestamps.hpp"
#include "cio_lio_core/profiler.hpp"
#include "cio_lio_ros/utils/utils.hpp"
// ros
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
// other
#include <stdexcept>

namespace cio_lio::ros {

// Sequential variant of the LIO node: IMU and LiDAR are processed inline on
// the rclcpp executor thread. The IMU callback feeds add_imu_measurement and
// publishes IMU-rate odometry; the LiDAR callback runs register_scan inline
// and publishes the lidar-rate odometry, deskewed scan, and TF (by default).
class OnlineImuRateNode : public BaseNode {
public:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_at_imu_rate_publisher;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub;
  core::Timer timer;

  bool tf_at_imu_rate = false;

  OnlineImuRateNode(const OnlineImuRateNode&) = delete;
  OnlineImuRateNode(OnlineImuRateNode&&) = delete;
  OnlineImuRateNode& operator=(const OnlineImuRateNode&) = delete;
  OnlineImuRateNode& operator=(OnlineImuRateNode&&) = delete;

  explicit OnlineImuRateNode(const rclcpp::NodeOptions& options)
      : BaseNode("cio_lio_online_imu_rate_node", options), timer("cio LIO Online IMU-rate Node") {
    tf_at_imu_rate = node->declare_parameter<bool>("seq.tf_at_imu_rate", tf_at_imu_rate);
    checkParameterOverrides();

    // Task 91: a fixed relative name, changed with ROS remapping (was the seq.odom_at_imu_rate_topic parameter).
    const rclcpp::QoS publisher_qos((rclcpp::SystemDefaultsQoS().keep_last(1).durability_volatile()));
    odom_at_imu_rate_publisher =
        node->create_publisher<nav_msgs::msg::Odometry>("cio_lio/odom_at_imu_rate", publisher_qos);

    RCLCPP_INFO_STREAM(node->get_logger(),
                       "OnlineImuRateNode publishing IMU-rate odometry to "
                           << odom_at_imu_rate_publisher->get_topic_name()
                           << ", TF rate: " << (tf_at_imu_rate ? "imu" : "lidar"));

    const auto qos_imu = rclcpp::SensorDataQoS().keep_last(100);
    const auto qos_lidar = lidarQos();

    imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, qos_imu, [this](const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg) { imu_callback(imu_msg); });

    lidar_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, qos_lidar,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg) { lidar_callback(lidar_msg); });
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() {
    return node->get_node_base_interface();
  }

  void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg) {
    std::shared_lock<std::shared_mutex> pipeline_lock(m_pipeline_mutex);
    if (!ensure_frame_and_extrinsics(imu_frame, imu_msg->header.frame_id, "IMU")) {
      return;
    }

    const auto imu_data = validate_and_filter_imu(*imu_msg);
    if (!imu_data.has_value()) {
      return;
    }
    lio->add_imu_measurement(extrinsic_imu2base, *imu_data);

    if (!(lio->imu_state.time > core::Nsec{0})) {
      // Skip publishing before the first successful registration: until then,
      // imu_state has not been seeded from a real lidar pose. add_imu_measurement
      // leaves imu_state.time at zero in that pre-init phase.
      return;
    }
    publish_odometry(lio->imu_state, odom_at_imu_rate_publisher);
    if (tf_at_imu_rate) {
      publish_tf(lio->imu_state);
    }
  }

  void lidar_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg) {
    std::shared_lock<std::shared_mutex> pipeline_lock(m_pipeline_mutex);
    if (!ensure_frame_and_extrinsics(lidar_frame, lidar_msg->header.frame_id, "LiDAR")) {
      return;
    }

    try {
      const auto [timestamps, scan] = process_lidar_msg(lidar_msg);
      if (scan.size() < 10) {
        RCLCPP_WARN_STREAM(node->get_logger(),
                           "Dropping LiDAR frame with too few valid points (" << scan.size() << ").");
        return;
      }
      if (!validate_lidar_timestamp(timestamps.max)) {
        return;
      }
      const core::Vector3dVector deskewed_frame = register_scan_locked(scan, timestamps.times);
      if (deskewed_frame.empty()) {
        // first frame is skipped and an empty frame is returned. nothing to publish.
        return;
      }
      publish_lidar_outputs(deskewed_frame);
      publish_tf(lio->lidar_state);
    } catch (const std::exception& ex) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Encountered error, dropping frame. Error: " << ex.what());
    }
  }

};

} // namespace cio_lio::ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(cio_lio::ros::OnlineImuRateNode)
