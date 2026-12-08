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
#include "cio_lio_core/process_timestamps.hpp"
#include "cio_lio_core/profiler.hpp"
#include "cio_lio_ros/utils/utils.hpp"
// other
#include <array>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
// stall diagnosis (m_debug_watchdog_s > 0 only)
#if defined(__linux__) && defined(SYS_gettid) && defined(SYS_tgkill)
#include <execinfo.h>
#include <sys/syscall.h>
#include <unistd.h>
#define CIO_LIO_HAS_LINUX_WATCHDOG 1
#else
#define CIO_LIO_HAS_LINUX_WATCHDOG 0
#endif

namespace {
using namespace std::literals;

#if CIO_LIO_HAS_LINUX_WATCHDOG
long currentTid() { return static_cast<long>(::syscall(SYS_gettid)); }

// Prints the interrupted thread's stack to stderr. backtrace() is not formally async-signal-safe, but it is
// warmed up before the first signal and this only runs once the node is already deadlocked.
void dumpStackHandler(int /*signal*/) {
  std::array<void*, 64> frames{};
  const int depth = ::backtrace(frames.data(), static_cast<int>(frames.size()));
  std::array<char, 64> header{};
  const int length = std::snprintf(header.data(), header.size(), "[WATCHDOG] stack of tid %ld\n", currentTid());
  if (length > 0) {
    [[maybe_unused]] const auto written = ::write(STDERR_FILENO, header.data(), static_cast<size_t>(length));
  }
  ::backtrace_symbols_fd(frames.data(), depth, STDERR_FILENO);
}

// One line per thread: tid, name, and the raw syscall it sits in (for futex, the 2nd field is the waited-on
// address). Read from inside the process, which ptrace_scope does not restrict.
std::string threadTable() {
  std::ostringstream table;
  for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
    std::string name;
    std::string syscall_line;
    std::ifstream(entry.path() / "comm") >> name;
    std::getline(std::ifstream(entry.path() / "syscall"), syscall_line);
    table << "\n  tid " << entry.path().filename().string() << " " << name << " syscall " << syscall_line;
  }
  return table.str();
}

// Signals every other thread of this process so each one prints its own stack.
void dumpAllStacks() {
  struct sigaction action{};
  action.sa_handler = dumpStackHandler;
  action.sa_flags = SA_RESTART;
  sigemptyset(&action.sa_mask);
  const int signal_number = SIGRTMIN + 5;
  ::sigaction(signal_number, &action, nullptr);
  const long self = currentTid();
  for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
    const long tid = std::stol(entry.path().filename().string());
    if (tid != self) {
      ::syscall(SYS_tgkill, ::getpid(), tid, signal_number);
      std::this_thread::sleep_for(std::chrono::milliseconds(200)); // keep the dumps from interleaving
    }
  }
}
#else
long currentTid() { return 0; }
std::string threadTable() { return {}; }
void dumpAllStacks() {}
#endif
} // namespace

namespace cio_lio::ros {

ThreadedNode::ThreadedNode(const std::string& node_name, const rclcpp::NodeOptions& options) : BaseNode(node_name, options) {
  max_lidar_buffer_size = static_cast<size_t>(node->declare_parameter<int>(
      "async.max_lidar_buffer_size", static_cast<int>(max_lidar_buffer_size)));
  max_imu_buffer_size = static_cast<size_t>(node->declare_parameter<int>(
      "async.max_imu_buffer_size", static_cast<int>(max_imu_buffer_size)));
  truth_init_pending = !init_truth_topic.empty();
  m_debug_watchdog_s = node->declare_parameter<double>("debug_watchdog_s", m_debug_watchdog_s);
  start_workers();
}

void ThreadedNode::start_workers() {
  m_workers_running.store(true, std::memory_order_release);
  preprocess_thread = std::jthread([this](const std::stop_token& stop) { preprocess_loop(stop); });
  odometry_thread = std::jthread([this]() { odometry_loop(); });
  if (m_debug_watchdog_s > 0.0) {
    m_watchdog_thread = std::jthread([this](const std::stop_token& stop) { watchdogLoop(stop); });
  }
}

void ThreadedNode::stop_workers() {
  m_workers_running.store(false, std::memory_order_release);
  preprocess_thread.request_stop();
  sync_condition_variable.notify_all();
  odometry_condition_variable.notify_all();
  if (m_watchdog_thread.joinable()) {
    m_watchdog_thread.request_stop();
    m_watchdog_thread.join();
  }
  if (preprocess_thread.joinable()) {
    preprocess_thread.join();
  }
  if (odometry_thread.joinable()) {
    odometry_thread.join();
  }
}

bool ThreadedNode::reset_odometry(std::string& message) {
  std::unique_lock<std::shared_mutex> pipeline_lock(m_pipeline_mutex);
  stop_workers();
  {
    std::lock_guard<std::mutex> map_lock(local_map_mutex);
    {
      std::lock_guard<std::mutex> buffer_lock(buffer_mutex);
      std::queue<core::ImuControl> empty_imu;
      std::queue<LidarFrame> empty_lidar;
      imu_buffer.swap(empty_imu);
      lidar_buffer.swap(empty_lidar);
      atomic_can_process.store(false, std::memory_order_release);
      preprocess_busy.store(false, std::memory_order_release);
    }
    {
      std::lock_guard<std::mutex> odom_lock(odometry_mutex);
      std::queue<core::LIO::PreprocessedFrame> empty_odom;
      odometry_queue.swap(empty_odom);
      odometry_busy.store(false, std::memory_order_release);
    }
    truth_init_pending = !init_truth_topic.empty();
    truth_samples.clear();
    startup_imu.clear();
    m_scans_done.store(0, std::memory_order_relaxed);
    m_preprocess_phase.store(PHASE_IDLE, std::memory_order_relaxed);
    m_odometry_phase.store(PHASE_IDLE, std::memory_order_relaxed);
    m_callback_phase.store(PHASE_IDLE, std::memory_order_relaxed);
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
  }
  start_workers();
  message = "Odometry reset successfully.";
  RCLCPP_INFO(node->get_logger(), "%s", message.c_str());
  return true;
}

void ThreadedNode::watchdogLoop(const std::stop_token& stop) {
#if CIO_LIO_HAS_LINUX_WATCHDOG
  {
    // warm up backtrace() (it loads libgcc lazily, which must not happen inside the signal handler)
    std::array<void*, 4> frames{};
    ::backtrace(frames.data(), static_cast<int>(frames.size()));
  }
#endif
  bool stacks_dumped = false;
  std::uint64_t last_done = m_scans_done.load();
  auto last_progress = std::chrono::steady_clock::now();
  auto last_report = last_progress - std::chrono::hours(1);
  while (!stop.stop_requested() && atomic_node_running && m_workers_running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const auto now = std::chrono::steady_clock::now();
    const std::uint64_t done = m_scans_done.load();
    if (done != last_done) {
      last_done = done;
      last_progress = now;
      continue;
    }
    const double stalled_s = std::chrono::duration<double>(now - last_progress).count();
    // Before the first scan the clock starts with the first sensor callback (stalls also hit scan 0/1).
    if (done == 0 && m_callback_phase.load() == PHASE_IDLE) {
      last_progress = now;
      continue;
    }
    if (stalled_s < m_debug_watchdog_s || now - last_report < std::chrono::seconds(30)) {
      continue;
    }
    last_report = now;
    // try_lock only: the watchdog must never block on what it is diagnosing.
    std::ostringstream report;
    report << "[WATCHDOG] no scan finished for " << stalled_s << " s after " << done
           << " scans. phases: preprocess " << m_preprocess_phase.load() << ", odometry " << m_odometry_phase.load()
           << ", callback " << m_callback_phase.load() << "; can_process " << atomic_can_process.load();
    if (std::unique_lock buffer_lock(buffer_mutex, std::try_to_lock); buffer_lock.owns_lock()) {
      report << "; buffer_mutex free (lidar " << lidar_buffer.size() << ", imu " << imu_buffer.size() << ")";
    } else {
      report << "; buffer_mutex HELD";
    }
    if (std::unique_lock odometry_lock(odometry_mutex, std::try_to_lock); odometry_lock.owns_lock()) {
      report << "; odometry_mutex free (queue " << odometry_queue.size() << ")";
    } else {
      report << "; odometry_mutex HELD";
    }
    report << "; LIO state mutex " << (lio->stateMutexFree() ? "free" : "HELD");
    report << "\n  tids: preprocess " << m_preprocess_tid.load() << ", odometry " << m_odometry_tid.load()
           << ", callbacks " << m_callback_tid.load() << "; addresses: buffer_mutex " << &buffer_mutex
           << ", odometry_mutex " << &odometry_mutex << ", sync_cv " << &sync_condition_variable << ", odometry_cv "
           << &odometry_condition_variable << ", LIO state mutex " << lio->stateMutexAddress()
           << threadTable();
    RCLCPP_ERROR_STREAM(node->get_logger(), report.str());
    if (!stacks_dumped) {
      stacks_dumped = true;
      dumpAllStacks();
    }
  }
}

void ThreadedNode::imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg) {
  std::shared_lock<std::shared_mutex> pipeline_lock(m_pipeline_mutex);
  if (!ensure_frame_and_extrinsics(imu_frame, imu_msg->header.frame_id, "IMU")) {
    return;
  }
  const auto imu_data = validate_and_filter_imu(*imu_msg);
  if (!imu_data.has_value()) {
    return;
  }
  if (truth_init_pending) {
    startup_imu.push_back(*imu_data);
  }
  if (m_debug_watchdog_s > 0.0 && m_callback_tid.load(std::memory_order_relaxed) == 0) {
    m_callback_tid.store(currentTid());
  }
  m_callback_phase.store(CB_IMU_LOCK, std::memory_order_relaxed);
  bool can_process = false;
  {
    std::lock_guard lock(buffer_mutex);
    if (max_imu_buffer_size > 0 && imu_buffer.size() >= max_imu_buffer_size) {
      imu_buffer.pop();
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                           "IMU buffer limit (%zu) reached. Dropping oldest IMU sample.", max_imu_buffer_size);
    }
    imu_buffer.push(*imu_data);
    can_process = !lidar_buffer.empty() && imu_buffer.back().time > lidar_buffer.front().timestamps.max;
    atomic_can_process.store(can_process, std::memory_order_release);
  }
  m_callback_phase.store(CB_DONE, std::memory_order_relaxed);
  if (can_process) {
    sync_condition_variable.notify_one();
  }
}

void ThreadedNode::lidar_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& lidar_msg) {
  std::shared_lock<std::shared_mutex> pipeline_lock(m_pipeline_mutex);
  if (!ensure_frame_and_extrinsics(lidar_frame, lidar_msg->header.frame_id, "LiDAR")) {
    return;
  }
  m_callback_phase.store(CB_LIDAR_LOCK, std::memory_order_relaxed);
  {
    std::lock_guard lock(buffer_mutex);
    if (lidar_buffer.size() >= max_lidar_buffer_size) {
      RCLCPP_WARN_STREAM(node->get_logger(), "Registration lidar buffer limit reached. Dropping frame.");
      sync_condition_variable.notify_one();
      m_callback_phase.store(CB_DONE, std::memory_order_relaxed);
      return;
    }
  }
  try {
    m_callback_phase.store(CB_LIDAR_PARSE, std::memory_order_relaxed);
    auto [timestamps, scan] = process_lidar_msg(lidar_msg);
    if (scan.size() < 10) {
      RCLCPP_WARN_STREAM(node->get_logger(),
                         "Dropping LiDAR frame with too few valid points (" << scan.size() << ").");
      m_callback_phase.store(CB_DONE, std::memory_order_relaxed);
      return;
    }
    if (!validate_lidar_timestamp(timestamps.max)) {
      m_callback_phase.store(CB_DONE, std::memory_order_relaxed);
      return;
    }
    if (truth_init_pending) {
      m_callback_phase.store(CB_TRUTH_INIT, std::memory_order_relaxed);
      const auto init = utils::truthInitAt(truth_samples, startup_imu, core::to_seconds(timestamps.max));
      if (!init) {
        m_callback_phase.store(CB_DONE, std::memory_order_relaxed);
        return;
      }
      lio->setInitialState(init->attitude, init->velocity_body);
      truth_init_pending = false;
      startup_imu.clear();
      RCLCPP_INFO_STREAM(node->get_logger(), "Start-up from ground truth, body velocity "
                                                 << init->velocity_body.transpose());
    }
    m_callback_phase.store(CB_LIDAR_LOCK, std::memory_order_relaxed);
    bool can_process = false;
    {
      std::lock_guard lock(buffer_mutex);
      lidar_buffer.emplace(std::move(timestamps), std::move(scan));
      can_process = !imu_buffer.empty() && imu_buffer.back().time > lidar_buffer.front().timestamps.max;
      atomic_can_process.store(can_process, std::memory_order_release);
    }
    m_callback_phase.store(CB_DONE, std::memory_order_relaxed);
    if (can_process) {
      sync_condition_variable.notify_one();
    }
  } catch (const std::exception& ex) {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Encountered error, dropping frame: Error. " << ex.what());
  }
}

void ThreadedNode::preprocess_loop(const std::stop_token& stop) {
  m_preprocess_tid.store(currentTid());
  while (rclcpp::ok() && atomic_node_running && m_workers_running && !stop.stop_requested()) {
    SCOPED_PROFILER("ROS Preprocess Loop");
    m_preprocess_phase.store(PRE_WAIT_DATA, std::memory_order_relaxed);
    std::unique_lock buffer_lock(buffer_mutex);
    sync_condition_variable.wait(buffer_lock, [this]() {
      return !atomic_node_running || !m_workers_running || atomic_can_process.load(std::memory_order_acquire);
    });
    m_preprocess_phase.store(PRE_ADD_IMU, std::memory_order_relaxed);
    if (!atomic_node_running || !m_workers_running || stop.stop_requested()) {
      // node could have been killed or reset after waiting on the cv
      break;
    }
    LidarFrame frame = std::move(lidar_buffer.front());
    lidar_buffer.pop();
    preprocess_busy = true;
    const auto& [timestamps, scan] = frame;
    const auto& [start_stamp, end_stamp, time_vector] = timestamps;
    for (; !imu_buffer.empty() && imu_buffer.front().time < end_stamp; imu_buffer.pop()) {
      const core::ImuControl& imu_data = imu_buffer.front();
      lio->add_imu_measurement(extrinsic_imu2base, imu_data);
    }
    // check if there are more messages buffered already
    atomic_can_process.store(
        !imu_buffer.empty() && !lidar_buffer.empty() && imu_buffer.back().time > lidar_buffer.front().timestamps.max,
        std::memory_order_release);
    buffer_lock.unlock(); // we dont touch the buffers anymore

    try {
      // Task 34: only the (relatively cheap) clip/downsample/deskew work happens here -- ICP align and map
      // update now run on odometry_thread, decoupled via odometry_queue, so this thread can already start
      // preprocessing the next scan while odometry_thread is still finishing this one. Task 95: preprocess() first
      // waits for odometry_thread to commit the previous scan's state, so the overlap is with its map update.
      m_preprocess_phase.store(PRE_PREPROCESS, std::memory_order_relaxed);
      core::LIO::PreprocessedFrame pre = lio->preprocess(extrinsic_lidar2base, scan, time_vector, stop);

      m_preprocess_phase.store(PRE_WAIT_QUEUE, std::memory_order_relaxed);
      std::unique_lock odometry_lock(odometry_mutex);
      odometry_condition_variable.wait(odometry_lock, [this]() {
        return !atomic_node_running || !m_workers_running || odometry_queue.size() < max_odometry_queue_size;
      });
      if (!atomic_node_running || !m_workers_running || stop.stop_requested()) {
        preprocess_busy = false;
        break;
      }
      odometry_queue.push(std::move(pre));
      odometry_lock.unlock();
      odometry_condition_variable.notify_one();
    } catch (const core::PreprocessCancelled&) {
      // Task 95: shutting down or resetting while the previous frame will never be aligned.
      preprocess_busy = false;
      break;
    } catch (const std::invalid_argument& ex) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Encountered error, dropping frame. Error: " << ex.what());
    }
    preprocess_busy = false;
  }
  odometry_condition_variable.notify_all();
}

void ThreadedNode::odometry_loop() {
  m_odometry_tid.store(currentTid());
  while (rclcpp::ok() && atomic_node_running && m_workers_running) {
    SCOPED_PROFILER("ROS Odometry Loop");
    m_odometry_phase.store(ODO_WAIT_FRAME, std::memory_order_relaxed);
    std::unique_lock odometry_lock(odometry_mutex);
    odometry_condition_variable.wait(odometry_lock, [this]() {
      return !atomic_node_running || !m_workers_running || !odometry_queue.empty();
    });
    if (!atomic_node_running || !m_workers_running) {
      // node could have been killed or reset after waiting on the cv
      break;
    }
    core::LIO::PreprocessedFrame pre = std::move(odometry_queue.front());
    odometry_queue.pop();
    odometry_busy = true;
    odometry_lock.unlock(); // we dont touch the queue anymore
    odometry_condition_variable.notify_one(); // wake a preprocess_thread blocked on queue space

    try {
      m_odometry_phase.store(ODO_ALIGN, std::memory_order_relaxed);
      const core::Vector3dVector deskewed_frame = align_and_update_locked(pre);
      m_odometry_phase.store(ODO_PUBLISH, std::memory_order_relaxed);
      if (!deskewed_frame.empty()) {
        // TODO: first frame is skipped and an empty frame is returned. improve how we handle this
        publish_lidar_outputs(deskewed_frame);
        publish_tf(lio->lidar_state);
      }
    } catch (const std::invalid_argument& ex) {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Encountered error in align_and_update, dropping frame. Error: " << ex.what());
    }
    m_scans_done.fetch_add(1, std::memory_order_relaxed);
    odometry_busy = false;
  }
}

ThreadedNode::~ThreadedNode() {
  atomic_node_running = false;
  stop_workers();
}

} // namespace cio_lio::ros
namespace cio_lio::ros {
void ThreadedNode::truth_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose_msg) {
  if (!truth_init_pending) {
    return;
  }
  const auto& p = pose_msg->pose.position;
  const auto& q = pose_msg->pose.orientation;
  truth_samples.push_back({pose_msg->header.stamp.sec + pose_msg->header.stamp.nanosec * 1e-9,
                           Sophus::SE3d(Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized(),
                                        Eigen::Vector3d(p.x, p.y, p.z))});
}
} // namespace cio_lio::ros
