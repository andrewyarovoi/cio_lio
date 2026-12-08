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
#include "cio_lio_ros/base_node.hpp"
#include "cio_lio_ros/utils/truth_init.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
// stl
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <queue>
#include <stop_token>
#include <thread>
// ros
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace cio_lio::ros {

struct LidarFrame {
  core::Timestamps timestamps;
  core::Vector3dVector points;
};

class ThreadedNode : public BaseNode {
public:
  // Task 34: preprocessing (buffer drain + IMU injection + LIO::preprocess()) runs on its own persistent
  // worker thread, decoupled from odometry (ICP align + map update, LIO::align_and_update()) on a second
  // persistent worker thread -- glim-inspired cross-scan pipelining, replacing the single combined
  // registration_thread this class used to have. See cio_lio_core/lio.hpp's preprocess()/align_and_update()
  // doc comments for the concurrency contract this relies on (Task 95: preprocess() of scan k+1 waits for the state
  // commit of scan k; the stop token of preprocess_thread ends that wait at shutdown).
  std::jthread preprocess_thread;
  std::mutex buffer_mutex;
  std::condition_variable sync_condition_variable;
  std::atomic<bool> atomic_can_process = false;
  std::atomic<bool> preprocess_busy{false};
  std::atomic<bool> m_workers_running{true};
  std::queue<core::ImuControl> imu_buffer;
  std::queue<LidarFrame> lidar_buffer;
  size_t max_lidar_buffer_size = 50;
  size_t max_imu_buffer_size = 5000;

  // Bounded (depth 1) handoff from preprocess_thread to odometry_thread: a blocking-backpressure
  // double-buffer, not a drop-on-full buffer like lidar_buffer above -- every preprocessed frame must
  // still reach align_and_update(), just possibly with odometry lagging preprocessing by up to one scan.
  std::jthread odometry_thread;
  std::mutex odometry_mutex;
  std::condition_variable odometry_condition_variable;
  std::queue<core::LIO::PreprocessedFrame> odometry_queue;
  std::atomic<bool> odometry_busy{false};
  static constexpr size_t max_odometry_queue_size = 1;

  // Stall diagnosis (TASK.md, Task 61): each thread records where it is; when no scan completes for
  // m_debug_watchdog_s seconds (0 = off, the default), m_watchdog_thread prints every phase and which locks are
  // held. Phases are plain codes so recording them costs one relaxed atomic store.
  enum Phase : int {
    PHASE_IDLE = 0,
    PRE_WAIT_DATA = 1,
    PRE_ADD_IMU = 2,    // holds buffer_mutex, takes LIO's state mutex per sample
    PRE_PREPROCESS = 3, // LIO::preprocess (takes LIO's state mutex for its snapshot)
    PRE_WAIT_QUEUE = 4, // waiting for odometry_queue space
    ODO_WAIT_FRAME = 10,
    ODO_ALIGN = 11, // LIO::align_and_update
    ODO_PUBLISH = 12,
    CB_IMU_LOCK = 20, // imu_callback waiting for buffer_mutex
    CB_LIDAR_PARSE = 21,
    CB_TRUTH_INIT = 22, // truthInitAt / LIO::setInitialState
    CB_LIDAR_LOCK = 23, // lidar_callback waiting for buffer_mutex
    CB_DONE = 24
  };
  std::atomic<int> m_preprocess_phase{PHASE_IDLE};
  std::atomic<int> m_odometry_phase{PHASE_IDLE};
  std::atomic<int> m_callback_phase{PHASE_IDLE};
  std::atomic<std::uint64_t> m_scans_done{0};
  std::atomic<long> m_preprocess_tid{0};
  std::atomic<long> m_odometry_tid{0};
  std::atomic<long> m_callback_tid{0};
  double m_debug_watchdog_s = 0.0;
  std::jthread m_watchdog_thread;
  void watchdogLoop(const std::stop_token& stop);

  ThreadedNode() = delete;
  ThreadedNode(const std::string& node_name, const rclcpp::NodeOptions& options);

  void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg);
  void lidar_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg);
  void truth_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose_msg);
  // init_truth_topic start-up: scans are dropped until ground truth brackets one of them.
  bool truth_init_pending = false;
  std::vector<utils::TruthSample> truth_samples;
  std::vector<core::ImuControl> startup_imu;
  void preprocess_loop(const std::stop_token& stop);
  void odometry_loop();
  void start_workers();
  void stop_workers();
  bool reset_odometry(std::string& message) override;

  ~ThreadedNode() override;
  ThreadedNode(const ThreadedNode&) = delete;
  ThreadedNode(ThreadedNode&&) = delete;
  ThreadedNode& operator=(const ThreadedNode&) = delete;
  ThreadedNode& operator=(ThreadedNode&&) = delete;
};

} // namespace cio_lio::ros
