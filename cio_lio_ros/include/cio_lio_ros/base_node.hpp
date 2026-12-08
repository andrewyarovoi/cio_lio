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

#pragma once
#include "cio_lio_core/lio.hpp"
#include "cio_lio_core/process_timestamps.hpp"
// stl
#include <atomic>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <rclcpp/publisher.hpp>
#include <string>
#include <string_view>
#include <vector>
#include <thread>
#include <tuple>
// ros
#include "cio_lio_msgs/msg/map.hpp"
#include "geometry_msgs/msg/accel_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Eigenvalues>
namespace cio_lio::ros {
// Shared helper used by both the threaded and sequential nodes.
core::ImuControl imu_msg_to_imu_data(const sensor_msgs::msg::Imu& imu_msg);

/** Task 91: the parameters of the nodes themselves (topics, frames, extrinsics, publishing, logging), i.e. every
 *  parameter that is not a LIO::Config field (those are in cio_lio_core/lio_config_fields.hpp). The bench ignores them
 *  in a preset; BaseNode::checkParameterOverrides() warns if a node declares one that is missing here. */
const std::vector<std::string>& nodeParameterNames();

/** Task 91: keys a cio_lio YAML may hold for the launch file rather than the node (mode, rviz, namespace,
 *  remappings, ...), and the output-topic parameters the launch file turns into remappings. */
const std::vector<std::string>& launchConfigKeys();

class BaseNode {
public:
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<core::LIO> lio;
  core::TimestampProcessingConfig timestamp_proc_config;

  std::string imu_topic;
  std::string imu_frame = ""; // default: get from the first imu message
  std::string m_param_imu_frame = "";
  std::string lidar_topic;
  std::string lidar_frame = ""; // default: get from the first lidar message
  std::string m_param_lidar_frame = "";
  std::string base_frame = "os_sensor";
  std::string odom_frame = "odom";
  bool publish_in_body_frame = false;
  std::string body_frame = "body";
  // Task 91: the output topics have fixed relative names (cio_lio/odom, cio_lio/local_map, cio_lio/frame,
  // cio_lio/markers, ...), changed with ROS remapping instead of parameters.

  bool dump_results = false;
  // Ground-truth PoseStamped topic used once at start-up (init_v_truth); empty = static start-up.
  std::string init_truth_topic;
  // LiDAR subscription reliability (TASK.md, Task 61). Best effort (default) matches any publisher, including
  // live drivers that publish best effort, but never asks for a lost UDP fragment of a large cloud again;
  // reliable recovers them, and only matches reliable publishers (e.g. ros2 bag play).
  bool m_lidar_reliable_qos = false;
  rclcpp::QoS lidarQos() const;
  std::string results_dir = "results";
  std::string run_name = "cio_lio_run";

  bool publish_odom_tf = true;
  bool invert_odom_tf = false;
  bool publish_lidar_acceleration = false;
  bool publish_deskewed_scan = false;
  bool publish_local_map = false;
  bool publish_map_markers = false;

  core::LIO::Config m_lio_config{};
  Sophus::SE3d extrinsic_imu2base;
  Sophus::SE3d extrinsic_lidar2base;
  Sophus::SE3d extrinsic_base2body;
  bool m_cli_extrinsics_set = false;
  bool m_cli_base2body_set = false;
  bool m_base2body_is_identity = true;
  std::atomic<bool> m_base2body_resolved{false};
  std::atomic<bool> extrinsics_set{false};
  std::mutex m_extrinsics_mutex;

  std::mutex m_sensor_filter_mutex;
  core::Nsec m_last_imu_stamp{0};
  core::Nsec m_last_lidar_stamp{0};

  // Shared lock held by sensor callbacks; exclusive lock held by /reset_odometry.
  std::shared_mutex m_pipeline_mutex;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr frame_publisher;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_publisher;
  rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr lidar_accel_publisher;
  rclcpp::Publisher<cio_lio_msgs::msg::Map>::SharedPtr viz_pub;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr debug_initial_guess_publisher;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr debug_optimized_pose_publisher;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr debug_accepted_pose_publisher;
  // Investigation-only, Task 22: per-scan phase timing.
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_preprocess_time_publisher;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_icp_time_publisher;
  // Investigation-only, Task 30: 3-way split of preprocess_time_ms.
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_clip_time_publisher;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_deskew_time_publisher;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_downsample_time_publisher;
  // Investigation-only: cost of map.update() after ICP.
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_map_update_time_publisher;
  // Investigation-only: cost of DecoupledScanIndexer::compute() -- see ICPDebugInfo::decoupled_preprocess_time_ms.
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_decoupled_preprocess_time_publisher;
  // Investigation-only, Task 44: how many points actually reach ICP/the map per scan -- directly
  // comparable to glim's fixed random_downsample_target budget (see ICPDebugInfo's fields).
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_keypoints_count_publisher;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_filtered_frame_count_publisher;
#endif

  // map publish thread
  std::jthread map_publish_thead;
  core::Nsec publish_map_after = std::chrono::seconds(1);
  std::mutex local_map_mutex;

  // shutdown flag
  std::atomic<bool> atomic_node_running = true;

  BaseNode() = delete;
  BaseNode(const std::string& node_name, const rclcpp::NodeOptions& options);

  void parse_cli_extrinsics();
  bool check_and_set_extrinsics();

  /** Task 91: called by every concrete node once all its parameters are declared. A parameter given to the node
   *  (YAML, launch, command line) that it does not declare is an error, naming it, instead of being silently ignored;
   *  a LIO option removed in Task 91 is accepted, with a warning, only with the value the odometry now always uses
   *  (core::REMOVED_CONFIG_FIELDS). Also warns if the node declares a parameter missing from nodeParameterNames(). */
  void checkParameterOverrides() const;

  // Parse the message's frame_id into target_frame on first sight, throw if neither header nor static extrinsics
  // are usable, and report whether extrinsics are now set. Extrinsics are assumed static; if they change, switch
  // to querying TF inline per-message.
  bool ensure_frame_and_extrinsics(std::string& target_frame,
                                   const std::string& msg_frame,
                                   std::string_view kind);

  std::optional<core::ImuControl> validate_and_filter_imu(const sensor_msgs::msg::Imu& imu_msg);
  bool validate_lidar_timestamp(core::Nsec scan_end_stamp);
  void reset_sensor_filters();
  virtual bool reset_odometry(std::string& message);

  std::string output_child_frame() const;
  core::State to_output_frame(const core::State& state) const;

  std::tuple<core::Timestamps, core::Vector3dVector>
  process_lidar_msg(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg) const;

  core::Vector3dVector register_scan_locked(const core::Vector3dVector& scan, const core::TimestampVector& time_vector);

  // Task 34: mirrors register_scan_locked()'s local_map_mutex pattern, for ThreadedNode's odometry_thread,
  // which now calls LIO::align_and_update() (the phase that touches `map`) instead of the full
  // LIO::register_scan().
  core::Vector3dVector align_and_update_locked(const core::LIO::PreprocessedFrame& pre);

  void publish_lidar_outputs(const core::Vector3dVector& deskewed_frame) const;

  void publish_odometry(const core::State& state,
                        const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& publisher) const;
  void publish_tf(const core::State& state) const;
  void publish_lidar_accel(const core::State& state) const;
  void publish_map_loop();
  void dump_results_to_disk(const std::filesystem::path& results_dir, const std::string& run_name) const;

  virtual ~BaseNode();
  BaseNode(const BaseNode&) = delete;
  BaseNode(BaseNode&&) = delete;
  BaseNode& operator=(const BaseNode&) = delete;
  BaseNode& operator=(BaseNode&&) = delete;
};

} // namespace cio_lio::ros
