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
#include "cio_lio_map/bonxai_local_map.hpp"
#include "cio_lio_core/lio_config_fields.hpp"
#include "cio_lio_core/process_timestamps.hpp"
#include "cio_lio_ros/utils/utils.hpp"
#include <cio_lio_msgs/msg/voxel_covariance.hpp>
#include "cio_lio_msgs/msg/map.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
// other
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace {
using namespace std::literals;
using cio_lio::core::ConfigField;
using cio_lio::core::LIO;

// Task 91: one LIO::Config field as a ROS parameter, from the table of lio_config_fields.hpp. Its description, level
// and range go into the descriptor (ros2 param describe <node> <name>); read-only, since the odometry reads it once at
// start-up. ROS rejects a value outside the range at declaration, naming the parameter.
template <typename T>
void declareConfigField(rclcpp::Node& node, const ConfigField<T>& field, LIO::Config& config) {
  const std::string name(field.name);
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description =
      std::string(field.description) + " [" + std::string(cio_lio::core::toString(field.level)) + "]";
  descriptor.read_only = true;
  T& value = config.*field.member;
  if constexpr (std::is_same_v<T, bool>) {
    value = node.declare_parameter<bool>(name, value, descriptor);
  } else if constexpr (std::is_same_v<T, int>) {
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = field.min;
    range.to_value = field.max;
    range.step = 1;
    descriptor.integer_range.push_back(range);
    value = static_cast<int>(node.declare_parameter<std::int64_t>(name, value, descriptor));
  } else {
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = field.min;
    range.to_value = field.max;
    range.step = 0.0;
    descriptor.floating_point_range.push_back(range);
    // An integer given for a double (max_range: 100 in a YAML, max_range:=100 on the command line) means that double:
    // declare with it, instead of failing on the parameter type.
    const auto& overrides = node.get_node_parameters_interface()->get_parameter_overrides();
    const auto override_it = overrides.find(name);
    if (override_it != overrides.end() &&
        override_it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      const auto as_double = static_cast<double>(override_it->second.get<std::int64_t>());
      value = node.declare_parameter<double>(name, as_double, descriptor, /*ignore_override=*/true);
    } else {
      value = node.declare_parameter<double>(name, value, descriptor);
    }
  }
}

// The config.json of dump_results: every field of the table, by name.
nlohmann::json configToJson(const LIO::Config& config) {
  nlohmann::json json = nlohmann::json::object();
  cio_lio::core::visitConfigFields(
      [&](const auto& field) { json[std::string(field.name)] = config.*field.member; });
  return json;
}
} // namespace

namespace cio_lio::ros {

core::ImuControl imu_msg_to_imu_data(const sensor_msgs::msg::Imu& imu_msg) {
  core::ImuControl imu_data;
  imu_data.time = utils::to_ns(imu_msg.header.stamp);
  imu_data.angular_velocity = utils::ros_xyz_to_eigen_vector3d(imu_msg.angular_velocity);
  imu_data.acceleration = utils::ros_xyz_to_eigen_vector3d(imu_msg.linear_acceleration);
  return imu_data;
}

BaseNode::BaseNode(const std::string& node_name, const rclcpp::NodeOptions& options) {
  node = rclcpp::Node::make_shared(node_name, options);
  imu_topic = node->declare_parameter<std::string>("imu_topic");     // required
  lidar_topic = node->declare_parameter<std::string>("lidar_topic"); // required
  base_frame = node->declare_parameter<std::string>("base_frame", base_frame);
  if (base_frame.empty()) {
    base_frame = "os_sensor";
  }
  imu_frame = node->declare_parameter<std::string>("imu_frame", imu_frame);
  lidar_frame = node->declare_parameter<std::string>("lidar_frame", lidar_frame);
  m_param_imu_frame = imu_frame;
  m_param_lidar_frame = lidar_frame;
  odom_frame = node->declare_parameter<std::string>("odom_frame", odom_frame);
  publish_in_body_frame = node->declare_parameter<bool>("publish_in_body_frame", publish_in_body_frame);
  body_frame = node->declare_parameter<std::string>("body_frame", body_frame);
  if (body_frame.empty()) {
    body_frame = "body";
  }

  // tf
  publish_odom_tf = node->declare_parameter<bool>("publish_odom_tf", publish_odom_tf);
  invert_odom_tf = node->declare_parameter<bool>("invert_odom_tf", invert_odom_tf);
  tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
  if (publish_odom_tf) {
    tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
  }

  // publishing
  const rclcpp::QoS publisher_qos((rclcpp::SystemDefaultsQoS().keep_last(1).durability_volatile()));
  odom_publisher = node->create_publisher<nav_msgs::msg::Odometry>("cio_lio/odom", publisher_qos);
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  debug_initial_guess_publisher = node->create_publisher<nav_msgs::msg::Odometry>("cio_lio/debug/initial_guess", publisher_qos);
  debug_optimized_pose_publisher = node->create_publisher<nav_msgs::msg::Odometry>("cio_lio/debug/optimized_pose", publisher_qos);
  debug_accepted_pose_publisher = node->create_publisher<nav_msgs::msg::Odometry>("cio_lio/debug/accepted_pose", publisher_qos);
  debug_preprocess_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/preprocess_time_ms", publisher_qos);
  debug_icp_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/icp_time_ms", publisher_qos);
  debug_clip_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/clip_time_ms", publisher_qos);
  debug_deskew_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/deskew_time_ms", publisher_qos);
  debug_downsample_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/downsample_time_ms", publisher_qos);
  debug_map_update_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/map_update_time_ms", publisher_qos);
  debug_decoupled_preprocess_time_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/decoupled_preprocess_time_ms", publisher_qos);
  debug_keypoints_count_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/keypoints_count", publisher_qos);
  debug_filtered_frame_count_publisher = node->create_publisher<std_msgs::msg::Float64>("cio_lio/debug/filtered_frame_count", publisher_qos);
#endif

  publish_lidar_acceleration = node->declare_parameter<bool>("publish_lidar_acceleration", publish_lidar_acceleration);
  if (publish_lidar_acceleration) {
    lidar_accel_publisher =
        node->create_publisher<geometry_msgs::msg::AccelStamped>("cio_lio/lidar_acceleration", publisher_qos);
  }

  publish_deskewed_scan = node->declare_parameter<bool>("publish_deskewed_scan", publish_deskewed_scan);
  if (publish_deskewed_scan) {
    frame_publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>("cio_lio/frame", publisher_qos);
  }

  publish_local_map = node->declare_parameter<bool>("publish_local_map", publish_local_map);
  publish_map_markers = node->declare_parameter<bool>("publish_map_markers", publish_map_markers);
  // Declared even without publish_local_map, so that a configuration setting it is never an unknown parameter.
  const double publish_map_after_seconds =
      node->declare_parameter<double>("publish_map_after", core::to_seconds(publish_map_after));
  if (publish_local_map) {
    map_publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>("cio_lio/local_map", publisher_qos);
  }
  if (publish_map_markers) {
    viz_pub = node->create_publisher<cio_lio_msgs::msg::Map>("cio_lio/markers", publisher_qos);
  }
  if (publish_local_map || publish_map_markers) {
    publish_map_after = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(publish_map_after_seconds));
    map_publish_thead = std::jthread([this]() { publish_map_loop(); });
  }

  // lio params: every field of LIO::Config, from the one table (lio_config_fields.hpp, Task 91)
  core::visitConfigFields([&](const auto& field) { declareConfigField(*node, field, m_lio_config); });
  m_lidar_reliable_qos = node->declare_parameter<bool>("lidar_reliable_qos", m_lidar_reliable_qos);
  init_truth_topic = node->declare_parameter<std::string>("init_truth_topic", init_truth_topic);
  if (!init_truth_topic.empty()) {
    // Attitude and velocity come from ground truth + IMU instead of a static interval.
    m_lio_config.initialization_phase = false;
  }
  lio = std::make_unique<core::LIO>(m_lio_config);

  // Lidar per-point timestamp processing params, namespaced under lidar_timestamps.*
  timestamp_proc_config.multiplier_to_seconds = node->declare_parameter<double>(
      "lidar_timestamps.multiplier_to_seconds", timestamp_proc_config.multiplier_to_seconds);
  timestamp_proc_config.force_absolute =
      node->declare_parameter<bool>("lidar_timestamps.force_absolute", timestamp_proc_config.force_absolute);
  timestamp_proc_config.force_relative =
      node->declare_parameter<bool>("lidar_timestamps.force_relative", timestamp_proc_config.force_relative);

  // manually, if, define extrinsics
  parse_cli_extrinsics();

  reset_service = node->create_service<std_srvs::srv::Trigger>(
      "/reset_odometry",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>& /*request*/,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        std::string msg;
        response->success = reset_odometry(msg);
        response->message = std::move(msg);
      });

  RCLCPP_INFO_STREAM(node->get_logger(),
                     "Subscribed to IMU: "
                         << imu_topic << (!imu_frame.empty() ? " (frame " + imu_frame + ")" : "") << " and LiDAR: "
                         << lidar_topic << (!lidar_frame.empty() ? " (frame " + lidar_frame + ")" : "")
                         << ". Max number of threads: " << m_lio_config.max_num_threads << ". Publishing odometry to "
                         << odom_publisher->get_topic_name() << " (" << odom_frame << " -> " << output_child_frame()
                         << "), TF broadcast: "
                         << (publish_odom_tf ? (invert_odom_tf ? output_child_frame() + " -> " + odom_frame
                                                               : odom_frame + " -> " + output_child_frame())
                                             : "disabled")
                         << ". Deskewing is " << (lio->config.deskew ? "enabled" : "disabled") << "."
                         << (publish_deskewed_scan
                                 ? " Publishing the deskewed scan (in " + output_child_frame() + ") to " +
                                       std::string(frame_publisher->get_topic_name()) + "."
                                 : ""));

  // disk logging
  dump_results = node->declare_parameter<bool>("dump_results", dump_results);
  results_dir = node->declare_parameter<std::string>("results_dir", results_dir);
  run_name = node->declare_parameter<std::string>("run_name", run_name);
  rclcpp::on_shutdown([this]() {
    // i'll need to look into rclcpp::Context a bit more, but for now i think this callback should be called before
    // anything gets destroyed.
    if (dump_results) {
      // it is probably still a veery good idea to make dump_results_to_disk noexcept
      dump_results_to_disk(results_dir, run_name);
    }
  });

  RCLCPP_INFO(node->get_logger(), "cio LIO Node is up!");
}

const std::vector<std::string>& nodeParameterNames() {
  static const std::vector<std::string> names{
      // BaseNode
      "imu_topic", "lidar_topic", "base_frame", "imu_frame", "lidar_frame", "odom_frame",
      "publish_in_body_frame", "body_frame", "extrinsic_base2body_quat_xyzw_xyz",
      "publish_odom_tf", "invert_odom_tf",
      "publish_lidar_acceleration", "publish_deskewed_scan", "publish_local_map", "publish_map_markers",
      "publish_map_after",
      "lidar_reliable_qos", "init_truth_topic", "lidar_timestamps.multiplier_to_seconds",
      "lidar_timestamps.force_absolute", "lidar_timestamps.force_relative", "extrinsic_imu2base_quat_xyzw_xyz",
      "extrinsic_lidar2base_quat_xyzw_xyz", "dump_results", "results_dir", "run_name",
      // ThreadedNode (online and offline nodes)
      "async.max_lidar_buffer_size", "async.max_imu_buffer_size", "debug_watchdog_s",
      // OnlineImuRateNode
      "seq.tf_at_imu_rate",
      // OfflineNode
      "bag_path", "skip_to_time", "publish_bag_progress"};
  return names;
}

const std::vector<std::string>& launchConfigKeys() {
  static const std::vector<std::string> keys{"mode", "odom_at_imu_rate", "use_composition", "config_file", "rviz",
                                             "rviz_config_file",
                                             "log_level", "namespace", "remappings",
                                             // output-topic parameters before Task 91, now remappings
                                             "odom_topic", "map_topic", "deskewed_scan_topic",
                                             "seq.odom_at_imu_rate_topic"};
  return keys;
}

void BaseNode::checkParameterOverrides() const {
  const auto& logger = node->get_logger();
  std::vector<std::string> unknown;
  for (const auto& [name, value] : node->get_node_parameters_interface()->get_parameter_overrides()) {
    if (node->has_parameter(name)) {
      continue;
    }
    if (const auto* removed = core::findRemovedConfigField(name); removed != nullptr) {
      const std::string error = core::removedConfigFieldError(*removed, rclcpp::to_string(value), lio->config.pose_cov);
      if (!error.empty()) {
        RCLCPP_FATAL_STREAM(logger, "Parameter " << name << ": " << error);
        throw std::invalid_argument("parameter " + name + ": " + error);
      }
      RCLCPP_WARN_STREAM(logger, "Parameter " << name << " is ignored: the option was removed in Task 91"
                                              << (removed->fixed_value.empty()
                                                      ? std::string(", it no longer mattered")
                                                      : ", cio_lio always uses " + std::string(removed->fixed_value))
                                              << ". Delete it from the configuration.");
      continue;
    }
    unknown.push_back(name);
  }
  if (!unknown.empty()) {
    std::ostringstream names;
    for (std::size_t i = 0; i < unknown.size(); ++i) {
      names << (i > 0 ? ", " : "") << unknown[i];
    }
    const std::string message = "unknown parameter(s) for " + std::string(node->get_name()) + ": " + names.str() +
                                ". Check the spelling: `ros2 param list` shows the declared ones, the LIO parameters "
                                "are described in cio_lio_core/lio_config_fields.hpp.";
    RCLCPP_FATAL_STREAM(logger, message);
    throw std::invalid_argument(message);
  }
  // Developer check: every declared parameter is a LIO::Config field, a node parameter listed in
  // nodeParameterNames() (which the bench relies on), or one of rclcpp's own.
  std::vector<std::string> config_names;
  core::visitConfigFields([&](const auto& field) { config_names.emplace_back(field.name); });
  const auto& node_names = nodeParameterNames();
  for (const std::string& name : node->list_parameters({}, 0).names) {
    const bool known = std::find(config_names.begin(), config_names.end(), name) != config_names.end() ||
                       std::find(node_names.begin(), node_names.end(), name) != node_names.end() ||
                       name == "use_sim_time" || name == "start_type_description_service" ||
                       name.rfind("qos_overrides.", 0) == 0;
    if (!known) {
      RCLCPP_WARN_STREAM(logger, "Parameter " << name << " is declared but missing from nodeParameterNames(): add it "
                                                 "there, or cio_lio_bench rejects it in a preset.");
    }
  }
}

void BaseNode::parse_cli_extrinsics() {
  auto parse_extrinsic = [this](const std::string& param_name, const std::string& label, Sophus::SE3d& extrinsic) {
    // Task 91: integers written for the doubles ([0, 0, 0, 1, 0, 0, 0]) mean those doubles.
    std::vector<double> given;
    const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    const auto override_it = overrides.find(param_name);
    const bool integers = override_it != overrides.end() &&
                          override_it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY;
    if (integers) {
      for (const std::int64_t value : override_it->second.get<std::vector<std::int64_t>>()) {
        given.push_back(static_cast<double>(value));
      }
    }
    const std::vector<double> vec = node->declare_parameter<std::vector<double>>(
        param_name, given, rcl_interfaces::msg::ParameterDescriptor{}, /*ignore_override=*/integers);

    if (vec.size() != 7) {
      if (!vec.empty()) {
        RCLCPP_WARN_STREAM(node->get_logger(),
                           "Parameter '" << param_name << "' is set but has wrong size: " << vec.size()
                                         << ". Expected 7 (qx, qy, qz, qw, x, y, z). check the value: "
                                         << Eigen::Map<const Eigen::VectorXd>(vec.data(), vec.size()).transpose());
      }
      return false;
    }
    Eigen::Quaterniond q(vec[3], vec[0], vec[1], vec[2]); // qw, qx, qy, qz
    if (q.norm() < 1e-6) {
      throw std::runtime_error(label + " extrinsic quaternion has zero norm");
    }
    extrinsic = Sophus::SE3d(q, Eigen::Vector3d(vec[4], vec[5], vec[6]));
    RCLCPP_INFO_STREAM(node->get_logger(), "Parsed " << label << " extrinsic as: " << extrinsic.log().transpose());
    return true;
  };
  const bool imu_ok = parse_extrinsic("extrinsic_imu2base_quat_xyzw_xyz", "imu", extrinsic_imu2base);
  const bool lidar_ok = parse_extrinsic("extrinsic_lidar2base_quat_xyzw_xyz", "lidar", extrinsic_lidar2base);
  m_cli_extrinsics_set = imu_ok && lidar_ok;
  extrinsics_set.store(m_cli_extrinsics_set, std::memory_order_release);

  m_cli_base2body_set = parse_extrinsic("extrinsic_base2body_quat_xyzw_xyz", "base2body", extrinsic_base2body);
  if (m_cli_base2body_set) {
    m_base2body_is_identity = extrinsic_base2body.log().norm() < 1e-8;
    m_base2body_resolved.store(true, std::memory_order_release);
  }
}

bool BaseNode::ensure_frame_and_extrinsics(std::string& target_frame,
                                           const std::string& msg_frame,
                                           std::string_view kind) {
  const bool body_ready = !publish_in_body_frame || m_base2body_resolved.load(std::memory_order_acquire);
  if (extrinsics_set.load(std::memory_order_acquire) && body_ready && (!target_frame.empty() || m_cli_extrinsics_set)) {
    return true;
  }
  std::lock_guard<std::mutex> lock(m_extrinsics_mutex);
  if (target_frame.empty()) {
    if (msg_frame.empty() && !extrinsics_set.load(std::memory_order_relaxed)) {
      throw std::runtime_error(std::string(kind) +
                               " message header has no frame id and we need it to query TF for the extrinsics. "
                               "Either specify the frame id or the extrinsic manually.");
    }
    target_frame = msg_frame;
    if (!target_frame.empty()) {
      RCLCPP_INFO_STREAM(node->get_logger(), "Parsed the " << kind << " frame id as: " << target_frame);
    }
  }
  return check_and_set_extrinsics();
}

bool BaseNode::check_and_set_extrinsics() {
  if (publish_in_body_frame && !m_base2body_resolved.load(std::memory_order_relaxed)) {
    if (tf_buffer->canTransform(body_frame, base_frame, tf2::TimePointZero, tf2::Duration::zero())) {
      if (const auto base2body_tf = utils::get_transform(tf_buffer, base_frame, body_frame, 0s)) {
        extrinsic_base2body = *base2body_tf;
        m_base2body_is_identity = extrinsic_base2body.log().norm() < 1e-8;
        m_base2body_resolved.store(true, std::memory_order_release);
        RCLCPP_INFO_STREAM(node->get_logger(), "Resolved TF " << base_frame << " -> " << body_frame
                                                              << ": " << extrinsic_base2body.log().transpose());
      }
    }
  }

  if (extrinsics_set.load(std::memory_order_relaxed)) {
    if (publish_in_body_frame && !m_base2body_resolved.load(std::memory_order_relaxed)) {
      m_base2body_is_identity = true;
      m_base2body_resolved.store(true, std::memory_order_release);
      RCLCPP_INFO_STREAM(node->get_logger(),
                         "No TF transform found between '" << base_frame << "' and '" << body_frame
                                                           << "'; assuming identity transform for body frame output.");
    }
    return true;
  }
  const std::optional<Sophus::SE3d> imu_transform = utils::get_transform(tf_buffer, imu_frame, base_frame, 0s);
  if (!imu_transform) {
    return false;
  }
  const std::optional<Sophus::SE3d> lidar_transform = utils::get_transform(tf_buffer, lidar_frame, base_frame, 0s);
  if (!lidar_transform) {
    return false;
  }
  extrinsic_imu2base = imu_transform.value();
  extrinsic_lidar2base = lidar_transform.value();
  if (publish_in_body_frame && !m_base2body_resolved.load(std::memory_order_relaxed)) {
    m_base2body_is_identity = true;
    m_base2body_resolved.store(true, std::memory_order_release);
    RCLCPP_INFO_STREAM(node->get_logger(),
                       "No TF transform found between '" << base_frame << "' and '" << body_frame
                                                         << "'; assuming identity transform for body frame output.");
  }
  extrinsics_set.store(true, std::memory_order_release);
  return true;
}

std::optional<core::ImuControl> BaseNode::validate_and_filter_imu(const sensor_msgs::msg::Imu& imu_msg) {
  core::ImuControl imu_data = imu_msg_to_imu_data(imu_msg);
  if (!imu_data.acceleration.allFinite() || !imu_data.angular_velocity.allFinite()) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Dropping IMU message with non-finite values.");
    return std::nullopt;
  }
  if (m_lio_config.max_imu_accel > 0.0 && imu_data.acceleration.norm() > m_lio_config.max_imu_accel) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Dropping IMU message with excessive acceleration norm (%.2f m/s^2).",
                         imu_data.acceleration.norm());
    return std::nullopt;
  }
  if (m_lio_config.max_imu_gyro > 0.0 && imu_data.angular_velocity.norm() > m_lio_config.max_imu_gyro) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Dropping IMU message with excessive angular velocity norm (%.2f rad/s).",
                         imu_data.angular_velocity.norm());
    return std::nullopt;
  }
  if (imu_data.time <= core::Nsec{0}) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Dropping IMU message with non-positive timestamp.");
    return std::nullopt;
  }

  std::lock_guard<std::mutex> lock(m_sensor_filter_mutex);
  if (m_last_imu_stamp > core::Nsec{0}) {
    const double dt = core::to_seconds(imu_data.time - m_last_imu_stamp);
    if (dt <= 0.0) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                           "Dropping out-of-order or duplicate IMU message (dt=%.6f s).", dt);
      return std::nullopt;
    }
    if (m_lio_config.min_imu_dt > 0.0 && dt < m_lio_config.min_imu_dt) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                           "Dropping artificially close IMU message (dt=%.6f s < min_imu_dt=%.6f s).",
                           dt, m_lio_config.min_imu_dt);
      return std::nullopt;
    }
  }
  m_last_imu_stamp = imu_data.time;
  return imu_data;
}

bool BaseNode::validate_lidar_timestamp(core::Nsec scan_end_stamp) {
  if (scan_end_stamp <= core::Nsec{0}) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Dropping LiDAR scan with non-positive timestamp.");
    return false;
  }
  std::lock_guard<std::mutex> lock(m_sensor_filter_mutex);
  if (m_last_lidar_stamp > core::Nsec{0}) {
    const double dt = core::to_seconds(scan_end_stamp - m_last_lidar_stamp);
    if (dt <= 0.0) {
      RCLCPP_WARN_STREAM(node->get_logger(),
                         "Dropping out-of-order or duplicate LiDAR scan (dt=" << dt << " s).");
      return false;
    }
    if (m_lio_config.min_lidar_dt > 0.0 && dt < m_lio_config.min_lidar_dt) {
      RCLCPP_WARN_STREAM(node->get_logger(),
                         "Dropping artificially close LiDAR scan (dt=" << dt << " s < min_lidar_dt="
                                                                       << m_lio_config.min_lidar_dt << " s).");
      return false;
    }
  }
  m_last_lidar_stamp = scan_end_stamp;
  return true;
}

void BaseNode::reset_sensor_filters() {
  std::lock_guard<std::mutex> lock(m_sensor_filter_mutex);
  m_last_imu_stamp = core::Nsec{0};
  m_last_lidar_stamp = core::Nsec{0};
}

bool BaseNode::reset_odometry(std::string& message) {
  std::unique_lock<std::shared_mutex> pipeline_lock(m_pipeline_mutex);
  std::lock_guard<std::mutex> map_lock(local_map_mutex);
  reset_sensor_filters();
  {
    std::lock_guard<std::mutex> ext_lock(m_extrinsics_mutex);
    if (!m_cli_extrinsics_set) {
      imu_frame = m_param_imu_frame;
      lidar_frame = m_param_lidar_frame;
      extrinsics_set.store(false, std::memory_order_release);
    }
    if (!m_cli_base2body_set) {
      extrinsic_base2body = Sophus::SE3d{};
      m_base2body_is_identity = true;
      m_base2body_resolved.store(false, std::memory_order_release);
    }
  }
  lio = std::make_unique<core::LIO>(m_lio_config);
  message = "Odometry reset successfully.";
  RCLCPP_INFO(node->get_logger(), "%s", message.c_str());
  return true;
}

std::string BaseNode::output_child_frame() const {
  return publish_in_body_frame ? body_frame : base_frame;
}

core::State BaseNode::to_output_frame(const core::State& state) const {
  if (!publish_in_body_frame || m_base2body_is_identity) {
    return state;
  }
  core::State out = state;
  out.pose = state.pose * extrinsic_base2body.inverse();
  const Eigen::Matrix6d adj = extrinsic_base2body.Adj();
  Eigen::Vector6d twist_base;
  twist_base.head<3>() = state.velocity;
  twist_base.tail<3>() = state.angular_velocity;
  const Eigen::Vector6d twist_body = adj * twist_base;
  out.velocity = twist_body.head<3>();
  out.angular_velocity = twist_body.tail<3>();
  out.pose_covariance = adj * state.pose_covariance * adj.transpose();
  return out;
}

std::tuple<core::Timestamps, core::Vector3dVector>
BaseNode::process_lidar_msg(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg) const {
  const core::Nsec header_stamp = utils::to_ns(lidar_msg->header.stamp);
  // Only pre-filter by min_range at the sensor origin when the lidar-to-base translation is negligible;
  // otherwise always filter NaNs/zeros here and let LIO's clip_scan() apply min_range in base_frame.
  const double read_min_range =
      (extrinsic_lidar2base.translation().norm() < 0.1) ? lio->config.min_range : 0.0;
  if (lio->config.deskew) {
    auto [scan, raw_timestamps] = utils::point_cloud2_to_eigen_with_timestamps(lidar_msg, read_min_range);
    if (scan.empty()) {
      return {{.min = header_stamp, .max = header_stamp, .times = {}}, {}};
    }
    const core::Timestamps timestamps = core::process_timestamps(raw_timestamps, header_stamp, timestamp_proc_config);
    return {timestamps, std::move(scan)};
  }
  RCLCPP_WARN_STREAM_ONCE(node->get_logger(), "Deskewing is disabled. Populating timestamps with static header time.");
  core::Vector3dVector scan = utils::point_cloud2_to_eigen(lidar_msg, read_min_range);
  return {{.min = header_stamp, .max = header_stamp, .times = core::TimestampVector(scan.size(), header_stamp)},
          std::move(scan)};
}

core::Vector3dVector BaseNode::register_scan_locked(const core::Vector3dVector& scan,
                                                    const core::TimestampVector& time_vector) {
  const core::LIO::PreprocessedFrame pre = lio->preprocess(extrinsic_lidar2base, scan, time_vector);
  if (publish_local_map || publish_map_markers) {
    std::lock_guard lock(local_map_mutex); // map publish thread may access map simultaneously
    return lio->align_and_update(pre);
  }
  return lio->align_and_update(pre);
}

rclcpp::QoS BaseNode::lidarQos() const {
  rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(10);
  if (m_lidar_reliable_qos) {
    qos.reliable();
  }
  return qos;
}

core::Vector3dVector BaseNode::align_and_update_locked(const core::LIO::PreprocessedFrame& pre) {
  if (publish_local_map || publish_map_markers) {
    std::lock_guard lock(local_map_mutex); // map publish thread may access map simultaneously
    return lio->align_and_update(pre);
  }
  return lio->align_and_update(pre);
}

void BaseNode::publish_lidar_outputs(const core::Vector3dVector& deskewed_frame) const {
  if (publish_deskewed_scan && frame_publisher) {
    std_msgs::msg::Header header;
    header.frame_id = output_child_frame();
    header.stamp = utils::to_ros_time(lio->lidar_state.time);
    if (publish_in_body_frame && !m_base2body_is_identity) {
      core::Vector3dVector body_frame_cloud(deskewed_frame.size());
      const Eigen::Matrix3d rotation = extrinsic_base2body.rotationMatrix();
      const Eigen::Vector3d translation = extrinsic_base2body.translation();
      std::transform(deskewed_frame.cbegin(), deskewed_frame.cend(), body_frame_cloud.begin(),
                     [&](const Eigen::Vector3d& p) { return rotation * p + translation; });
      frame_publisher->publish(utils::eigen_to_point_cloud2(body_frame_cloud, header));
    } else {
      frame_publisher->publish(utils::eigen_to_point_cloud2(deskewed_frame, header));
    }
  }
  publish_odometry(lio->lidar_state, odom_publisher);
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  if (lio->last_debug_info.has_value()) {
    const auto& debug_info = lio->last_debug_info.value();
    nav_msgs::msg::Odometry initial_guess_msg;
    initial_guess_msg.header.stamp = utils::to_ros_time(debug_info.lidar_time);
    initial_guess_msg.header.frame_id = odom_frame;
    initial_guess_msg.child_frame_id = base_frame;
    initial_guess_msg.pose.pose = utils::sophus_to_pose(debug_info.initial_guess);
    debug_initial_guess_publisher->publish(initial_guess_msg);

    nav_msgs::msg::Odometry optimized_pose_msg;
    optimized_pose_msg.header.stamp = utils::to_ros_time(debug_info.lidar_time);
    optimized_pose_msg.header.frame_id = odom_frame;
    optimized_pose_msg.child_frame_id = base_frame;
    optimized_pose_msg.pose.pose = utils::sophus_to_pose(debug_info.optimized_pose);
    debug_optimized_pose_publisher->publish(optimized_pose_msg);

    nav_msgs::msg::Odometry accepted_pose_msg;
    accepted_pose_msg.header.stamp = utils::to_ros_time(debug_info.lidar_time);
    accepted_pose_msg.header.frame_id = odom_frame;
    accepted_pose_msg.child_frame_id = base_frame;
    accepted_pose_msg.pose.pose = utils::sophus_to_pose(debug_info.accepted_pose);
    debug_accepted_pose_publisher->publish(accepted_pose_msg);

    std_msgs::msg::Float64 preprocess_time_msg;
    preprocess_time_msg.data = debug_info.preprocess_time_ms;
    debug_preprocess_time_publisher->publish(preprocess_time_msg);

    std_msgs::msg::Float64 icp_time_msg;
    icp_time_msg.data = debug_info.icp_time_ms;
    debug_icp_time_publisher->publish(icp_time_msg);

    std_msgs::msg::Float64 clip_time_msg;
    clip_time_msg.data = debug_info.clip_time_ms;
    debug_clip_time_publisher->publish(clip_time_msg);

    std_msgs::msg::Float64 deskew_time_msg;
    deskew_time_msg.data = debug_info.deskew_time_ms;
    debug_deskew_time_publisher->publish(deskew_time_msg);

    std_msgs::msg::Float64 downsample_time_msg;
    downsample_time_msg.data = debug_info.downsample_time_ms;
    debug_downsample_time_publisher->publish(downsample_time_msg);

    std_msgs::msg::Float64 map_update_time_msg;
    map_update_time_msg.data = debug_info.map_update_time_ms;
    debug_map_update_time_publisher->publish(map_update_time_msg);

    std_msgs::msg::Float64 decoupled_preprocess_time_msg;
    decoupled_preprocess_time_msg.data = debug_info.decoupled_preprocess_time_ms;
    debug_decoupled_preprocess_time_publisher->publish(decoupled_preprocess_time_msg);

    std_msgs::msg::Float64 keypoints_count_msg;
    keypoints_count_msg.data = debug_info.keypoints_count;
    debug_keypoints_count_publisher->publish(keypoints_count_msg);

    std_msgs::msg::Float64 filtered_frame_count_msg;
    filtered_frame_count_msg.data = debug_info.filtered_frame_count;
    debug_filtered_frame_count_publisher->publish(filtered_frame_count_msg);
  }
#endif
  if (publish_lidar_acceleration) {
    publish_lidar_accel(lio->lidar_state);
  }
}

void BaseNode::publish_odometry(const core::State& state,
                                const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& publisher) const {
  const core::State out = to_output_frame(state);
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = utils::to_ros_time(out.time);
  odom_msg.header.frame_id = odom_frame;
  odom_msg.child_frame_id = output_child_frame();
  odom_msg.pose.pose = utils::sophus_to_pose(out.pose);
  utils::eigen_vector3d_to_ros_xyz(out.velocity, odom_msg.twist.twist.linear);
  utils::eigen_vector3d_to_ros_xyz(out.angular_velocity, odom_msg.twist.twist.angular);
  // Task 65: the pose covariance (zero unless pose_cov is on) is a body-frame right perturbation [rho; phi];
  // ROS expects x y z and rotations about the fixed axes of header.frame_id: rotate both blocks by R.
  const Eigen::Matrix3d R = out.pose.rotationMatrix();
  const Eigen::Matrix3d R_t = R.transpose();
  Eigen::Matrix6d cov_odom;
  cov_odom.topLeftCorner<3, 3>().noalias() = R * out.pose_covariance.topLeftCorner<3, 3>() * R_t;
  cov_odom.topRightCorner<3, 3>().noalias() = R * out.pose_covariance.topRightCorner<3, 3>() * R_t;
  cov_odom.bottomLeftCorner<3, 3>().noalias() = R * out.pose_covariance.bottomLeftCorner<3, 3>() * R_t;
  cov_odom.bottomRightCorner<3, 3>().noalias() = R * out.pose_covariance.bottomRightCorner<3, 3>() * R_t;
  Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(odom_msg.pose.covariance.data()) = cov_odom;
  publisher->publish(odom_msg);
}

void BaseNode::publish_tf(const core::State& state) const {
  if (!publish_odom_tf || !tf_broadcaster) {
    return;
  }
  const core::State out = to_output_frame(state);
  const std::string child_frame = output_child_frame();
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = utils::to_ros_time(out.time);
  if (invert_odom_tf) {
    transform_msg.header.frame_id = child_frame;
    transform_msg.child_frame_id = odom_frame;
    transform_msg.transform = utils::sophus_to_transform(out.pose.inverse());
  } else {
    transform_msg.header.frame_id = odom_frame;
    transform_msg.child_frame_id = child_frame;
    transform_msg.transform = utils::sophus_to_transform(out.pose);
  }
  tf_broadcaster->sendTransform(transform_msg);
}

void BaseNode::publish_lidar_accel(const core::State& state) const {
  auto accel_msg = geometry_msgs::msg::AccelStamped();
  accel_msg.header.stamp = utils::to_ros_time(state.time);
  accel_msg.header.frame_id = base_frame;
  utils::eigen_vector3d_to_ros_xyz(state.linear_acceleration, accel_msg.accel.linear);
  lidar_accel_publisher->publish(accel_msg);
}

void BaseNode::publish_map_loop() {
  while (atomic_node_running) {
    std::this_thread::sleep_for(publish_map_after);
    if (!atomic_node_running) {
      break;
    }
    std::unique_lock lock(local_map_mutex);
    if (lio->map.empty()) {
      RCLCPP_WARN_ONCE(node->get_logger(), "Local map publish thread: Local map is empty.");
      continue;
    }

    core::Vector3dVector map_points;
    std::vector<core::visualizeInformation> covs_info;
    if (publish_local_map) {
      lio->map.pointcloud(map_points);
    }
    if (publish_map_markers) {
      lio->map.covariance_information(covs_info);
    }
    lock.unlock(); // we don't access the local map anymore

    std_msgs::msg::Header map_header;
    map_header.stamp = node->now();
    map_header.frame_id = odom_frame;
    if (publish_local_map && map_publisher) {
      map_publisher->publish(utils::eigen_to_point_cloud2(map_points, map_header));
    }
    if (publish_map_markers && viz_pub) {
      // publish covariance ellipsoids as visualization markers
      cio_lio_msgs::msg::Map rviz_msg;
      cio_lio_msgs::msg::VoxelCovariance voxel_cov;
      rviz_msg.set__header(map_header);
      rviz_msg.voxels.reserve(covs_info.size());

      for (const auto& cov : covs_info) {
        const auto& mean = std::get<0>(cov);
        voxel_cov.position.set__x(mean[0]);
        voxel_cov.position.set__y(mean[1]);
        voxel_cov.position.set__z(mean[2]);
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(voxel_cov.covariance.data()) = std::get<1>(cov);
        voxel_cov.set__point_num(std::get<2>(cov));
        rviz_msg.voxels.push_back(voxel_cov);
      }

      viz_pub->publish(rviz_msg);
    }
  }
}

BaseNode::~BaseNode() { atomic_node_running = false; }

void BaseNode::dump_results_to_disk(const std::filesystem::path& results_dir, const std::string& run_name) const {
  try {
    std::filesystem::create_directories(results_dir); // no error if exists
    int index = 0;
    std::filesystem::path output_dir = results_dir / (run_name + "_" + std::to_string(index));
    while (std::filesystem::exists(output_dir)) {
      ++index;
      output_dir = results_dir / (run_name + "_" + std::to_string(index));
    }
    std::filesystem::create_directory(output_dir);
    const std::filesystem::path output_file = output_dir / (run_name + "_tum_" + std::to_string(index) + ".txt");
    // dump poses
    if (std::ofstream file(output_file); file.is_open()) {
      for (const auto& [timestamp, pose] : lio->poses_with_timestamps) {
        const Eigen::Vector3d& translation = pose.translation();
        const Eigen::Quaterniond& quaternion = pose.so3().unit_quaternion();
        file << std::fixed << std::setprecision(6) << core::to_seconds(timestamp) << " " << translation.x() << " "
             << translation.y() << " " << translation.z() << " " << quaternion.x() << " " << quaternion.y() << " "
             << quaternion.z() << " " << quaternion.w() << "\n";
      }
      std::cout << "Poses written to " << std::filesystem::absolute(output_file) << "\n";
    }
    // dump config
    const nlohmann::json json_config = {{"config", configToJson(lio->config)}};
    const std::filesystem::path config_file = output_dir / "config.json";
    if (std::ofstream file(config_file); file.is_open()) {
      file << json_config.dump(4);
      std::cout << "Configuration written to " << config_file << "\n";
    }
  } catch (const std::filesystem::filesystem_error& ex) {
    std::cerr << "[WARNING] Cannot write files to disk, encountered filesystem error: " << ex.what() << "\n";
  }
}

} // namespace cio_lio::ros
