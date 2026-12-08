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

#include "cio_lio_ros/threaded_node.hpp"
#include "cio_lio_core/profiler.hpp"
#include "cio_lio_ros/utils/rosbag.hpp"
// other
#include <std_msgs/msg/float32_multi_array.hpp>

namespace {
template <typename T>
std::shared_ptr<T> deserialize_next_msg(const rclcpp::SerializedMessage& serialized_msg) {
  const auto msg = std::make_shared<T>();
  const rclcpp::Serialization<T> serializer;
  serializer.deserialize_message(&serialized_msg, msg.get());
  return msg;
}

using BagProgressPublisher = rclcpp::Publisher<std_msgs::msg::Float32MultiArray>;
} // namespace

namespace cio_lio::ros {
class OfflineNode : public ThreadedNode {
public:
  std::unique_ptr<utils::BufferableBag> bag;

  BagProgressPublisher::SharedPtr bag_progress_publisher;
  bool m_publish_bag_progress = true;

  float total_bag_msgs = 0;
  float processed_bag_msgs = 0;
  std::chrono::steady_clock::time_point bag_start_time;

  explicit OfflineNode(const rclcpp::NodeOptions& options)
      : ThreadedNode("cio_lio_offline_node", options), bag_start_time(std::chrono::steady_clock::now()) {
    // bag reading
    const tf2::Duration skip_to_time = tf2::durationFromSec(node->declare_parameter<double>("skip_to_time", 0.0));
    m_publish_bag_progress = node->declare_parameter<bool>("publish_bag_progress", m_publish_bag_progress);
    bag = std::make_unique<utils::BufferableBag>(node->declare_parameter<std::string>("bag_path"),
                                                 std::make_shared<utils::BufferableBag::TFBridge>(node),
                                                 init_truth_topic.empty()
                                                     ? std::vector<std::string>{imu_topic, lidar_topic}
                                                     : std::vector<std::string>{imu_topic, lidar_topic, init_truth_topic},
                                                 skip_to_time);
    checkParameterOverrides();
    total_bag_msgs = bag->message_count();
    if (m_publish_bag_progress) {
      bag_progress_publisher = node->create_publisher<std_msgs::msg::Float32MultiArray>("cio_lio/bag_progress", 10);
    }
  }

  void publish_bag_progress() const {
    if (!m_publish_bag_progress || !bag_progress_publisher) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    const float elapsed_seconds = std::chrono::duration<float>(now - bag_start_time).count();

    const float percent_complete = 100.0F * processed_bag_msgs / total_bag_msgs;
    const float avg_time_per_msg = (processed_bag_msgs > 0) ? elapsed_seconds / processed_bag_msgs : 0.0F;
    const float seconds_remaining = avg_time_per_msg * (total_bag_msgs - processed_bag_msgs);

    std_msgs::msg::Float32MultiArray progress_msg;
    progress_msg.layout.dim.resize(1);
    progress_msg.layout.dim[0].label = "percent_complete,seconds_remaining";
    progress_msg.layout.dim[0].size = 2;
    progress_msg.layout.dim[0].stride = 2;
    progress_msg.data = {percent_complete, seconds_remaining};

    bag_progress_publisher->publish(progress_msg);
  }

  void run() {
    while (rclcpp::ok() && !bag->finished()) {
      {
        size_t buffered_scans = 0;
        {
          std::lock_guard<std::mutex> lock(buffer_mutex);
          buffered_scans = lidar_buffer.size();
        }
        if (buffered_scans >= 0.9 * max_lidar_buffer_size) {
          RCLCPP_WARN_STREAM_ONCE(node->get_logger(),
                                  "Lidar buffer size: " << buffered_scans
                                                        << ", max_lidar_buffer_size: " << max_lidar_buffer_size
                                                        << ", throttling the bag reading thread as it's too fast.\n");
          // this is a hack. can be improved
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
          continue;
        }
      }
      const rosbag2_storage::SerializedBagMessage serialized_bag_msg = bag->PopNextMessage();
      const auto& topic_name = serialized_bag_msg.topic_name;
      const rclcpp::SerializedMessage serialized_msg(*serialized_bag_msg.serialized_data);

      // check the topic and call the appropriate callback
      if (topic_name == imu_topic) {
        const auto& imu_msg = deserialize_next_msg<sensor_msgs::msg::Imu>(serialized_msg);
        imu_callback(imu_msg);
      } else if (topic_name == lidar_topic) {
        const auto& lidar_msg = deserialize_next_msg<sensor_msgs::msg::PointCloud2>(serialized_msg);
        lidar_callback(lidar_msg);
      } else if (topic_name == init_truth_topic) {
        truth_callback(deserialize_next_msg<geometry_msgs::msg::PoseStamped>(serialized_msg));
      }

      processed_bag_msgs++;
      publish_bag_progress();
    }
    while (rclcpp::ok()) {
      // wait for the preprocess buffer to drain - leftover IMU after the last lidar scan is harmless
      bool preprocess_drained = false;
      {
        std::lock_guard<std::mutex> lock(buffer_mutex);
        preprocess_drained = lidar_buffer.empty() && !preprocess_busy.load();
      }
      // Task 34: also wait for the odometry stage (ICP align + map update, now decoupled onto its own
      // thread) to fully drain -- otherwise the offline node could exit while the last 1-2 scans are still
      // mid-flight in odometry_queue/odometry_thread, silently truncating the run. Each mutex is locked
      // only briefly to read its own condition -- never held across the sleep below.
      bool odometry_drained = false;
      if (preprocess_drained) {
        std::lock_guard<std::mutex> lock(odometry_mutex);
        odometry_drained = odometry_queue.empty() && !odometry_busy.load();
      }
      if (preprocess_drained && odometry_drained) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
};
} // namespace cio_lio::ros

int main(int argc, char** argv) {
  const cio_lio::core::Timer timer("CIO LIO Offline Node");
  rclcpp::init(argc, argv);
  auto node = cio_lio::ros::OfflineNode(rclcpp::NodeOptions());
  node.run();
  rclcpp::shutdown();
  return 0;
}
