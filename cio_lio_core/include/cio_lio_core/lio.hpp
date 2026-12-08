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
#include "cio_lio_map/bonxai_local_map.hpp"
#include "cio_lio_map/voxel_cell.hpp"
#include "cio_lio_map/covariance_informed_cell.hpp"
#include "cio_lio_map/decoupled_voxel_index.hpp"
#include "cio_lio_map/util.hpp"
#include "cio_lio_core/cloud_deskewing.hpp"
#include "cio_lio_core/imu_preintegration.hpp"
#include "cio_lio_core/pose_covariance.hpp"
#include <tbb/task_arena.h>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <stop_token>
#include <string>
namespace cio_lio::core  {
    using cio_lio::map::BonxaiLocalMap;
    using cio_lio::map::CovarianceInformedCell;
    using cio_lio::map::DecoupledPreprocessResult;
    using cio_lio::map::DecoupledScanIndexer;
    using cio_lio::map::GRAVITY_MAG;
    using cio_lio::map::gravity;
    using cio_lio::map::ImuBias;
    using cio_lio::map::ImuControl;
    using cio_lio::map::IntervalStats;
    using cio_lio::map::localMapConfiguration;
    using cio_lio::map::Nsec;
    using cio_lio::map::ReduceStrategy;
    using cio_lio::map::square;
    using cio_lio::map::State;
    using cio_lio::map::TimestampVector;
    using cio_lio::map::to_seconds;
    using cio_lio::map::Vector3dVector;
    using cio_lio::map::visualizeInformation;

    /** Task 95: thrown by preprocess() when its stop token is requested while it waits for align_and_update() of the
     *  previous scan; the caller is shutting down its pipeline and no frame is returned. */
    class PreprocessCancelled : public std::runtime_error {
    public:
        using std::runtime_error::runtime_error;
    };

    /** Configuration of the odometry: the 31 settable parameters (TASK.md Tasks 91, 97). What each one does, its level
     *  (platform, tuning, expert, experimental) and its admitted range are in lio_config_fields.hpp, the one table
     *  the ROS node, the bench, the JSON dump and the Python bindings are generated from. Task 91 removed 26 options
     *  that the standard configuration fixed; their values are now constants in lio.cpp. Task 93: one type for every
     *  cell type (BasicLIO<CellType>::Config, LIO::Config), so that the parameter table and the names stay one;
     *  the cell's own parameters are built from it by CellConfigFor<CellType>. */
    struct LIOConfig {
        // Task 92: the defaults are the standard configuration (T86, TASK.md Tasks 83-86, validated on the Odyssey and
        // Newer College benchmarks); a platform file sets only the platform level (config/platform_template.yaml).
        // --- platform: set by the sensor and the vehicle ---
        bool deskew = true;
        double min_range = 1.0;
        double max_range = 100.0;
        bool initialization_phase = true;  // the platform starts at rest (Task 96: a moving start biases the IMU)
        int max_num_threads = 2;           // Task 36
        double imu_gyro_noise_density = 3.5e-5;
        double imu_acc_noise_density = 2.0e-3;
        double imu_gyro_bias_sigma = 1.3e-3;
        // --- tuning: resolution, safety valve, cost ---
        double voxel_size = 0.5;
        double preprocess_voxel_size = 0.25;  // Task 44: map input; ICP keypoints at 0.25 * 4 = 1 m
        int icp_voxel_multiplier = 4;
        double max_pose_delta = 1.0;
        double convergence_criterion = 1e-4;  // Task 59
        bool pose_cov = true;                 // Tasks 65-74: never changes the trajectory
        double imu_integration_max_gap = 0.25;
        double min_lidar_dt = 0.02;
        double max_lidar_gap = 3.0;
        // --- expert: cell model, map viewpoint gate, pose covariance model ---
        double residual_sigma = 0.01;
        double quad_n_cls = 0.03;
        double quad_n_ratio = 20.0;  // Task 85
        double quad_n_robust = 3.0;
        int map_min_scans = 5;
        double map_update_min_translation = 0.20;  // Task 83 viewpoint gate (G20)
        double map_update_min_rotation = 2.0;
        double pose_cov_sigma = 0.05;
        double pose_cov_dt_sigma = 0.003;
        double min_imu_dt = 1e-4;
        double max_imu_dt = 0.1;
        double max_imu_accel = 100.0;
        double max_imu_gyro = 35.0;
        // --- experimental: off in the standard, or read only by the bench ---
        double velocity_filter_gain = 1.0;
        bool map_young_cell_fallback = false;
        int pose_cov_window_short = 10;
        int pose_cov_window_long = 50;
        double pose_cov_drift_trans = 1.0e-3;  // Task 75, measured on Odyssey
        double pose_cov_drift_roll = 0.0;
        double pose_cov_drift_pitch = 2.618e-5;
        double pose_cov_drift_yaw = 0.0;

        /** Throws std::invalid_argument, naming the parameter and its value, if a field is outside the range of
         *  lio_config_fields.hpp or the fields contradict each other (min_range >= max_range). LIO's constructor
         *  calls it. */
        void validate() const;
    };

    /** Task 93: the model parameters of a cell type, CellType::ModelConfig, built from the odometry configuration. A
     *  new cell type specializes it (its parameters then also need fields in LIOConfig and rows in
     *  lio_config_fields.hpp, so that the node, the bench and Python know them). */
    template <typename CellType>
    struct CellConfigFor;

    template <>
    struct CellConfigFor<CovarianceInformedCell> {
        static cio_lio::map::CellModelConfig make(const LIOConfig& config);
    };

    /** The LiDAR-inertial odometry, on a map of CellType cells (TASK.md Task 93): the cell computes its own
     *  contribution to the ICP (cio_lio_map/voxel_cell.hpp). The member definitions are in lio.cpp, with an explicit
     *  instantiation for each supported cell type (today CovarianceInformedCell, the LIO alias below); a new cell type
     *  is one more line there, plus one in bonxai_local_map.cpp for its map. The pose covariance (config.pose_cov)
     *  needs the CovarianceInformedCell interface. */
    template <cio_lio::map::VoxelCellType CellType>
    class BasicLIO {
    public:
    /** The odometry configuration, shared by every cell type (LIOConfig above). */
    using Config = LIOConfig;
    /** The map's cell type. */
    using Cell = CellType;
    /** Configuration parameters. */
  Config config;

  /** Diagnostics only (cio_lio_bench pose_cov_debug:=): the pose covariance also computes H0 without the robust
   *  weight and times the drift windows (last_pose_cov). The covariance itself does not change. */
  bool pose_cov_diagnostics = false;

  /** Local map. */
  BonxaiLocalMap<CellType> map;

  /** Current LiDAR state estimate. */
  State lidar_state;

  /** Output of preprocess(), consumed by align_and_update() (Task 34). Carries everything ICP/map-update needs
   *  so the two phases can run on different threads for different (adjacent) scans -- see preprocess()'s and
   *  align_and_update()'s doc comments for the concurrency contract this enables. */
  struct PreprocessedFrame {
    /** True only for the one-time first-scan bootstrap path: the map has already been seeded (if
     *  !initialization_phase) and lidar_state/imu_state/poses_with_timestamps already updated, entirely inside
     *  preprocess(). align_and_update() is then a no-op passthrough for this frame. */
    bool bootstrap = false;
    Nsec current_lidar_time{0};
    Sophus::SE3d initial_guess;
    /** DecoupledScanIndexer's base-pass output (fine_points, one deskewed point per preprocess voxel), returned to
     *  the caller as the deskewed/clipped frame and fed to the map. */
    Vector3dVector filtered_frame;
    /** ICP correspondence-search keypoints (the base pass regrouped at preprocess_voxel_size * icp_voxel_multiplier). */
    Vector3dVector keypoints;
    /** Pose covariance L1 (config.pose_cov): time of each keypoint relative to the end of the scan [s, <= 0], and
     *  what the deskew used from the IMU. */
    std::vector<double> keypoint_times;
    ScanImuStatistics imu_statistics;
    /** Task 83: IMU-integrated velocity at the end of the interval minus the mean velocity of the same IMU
     *  prediction, in the convention of State::velocity (the state keeps the end-of-interval velocity). */
    Eigen::Vector3d velocity_end_offset = Eigen::Vector3d::Zero();
    /** Task 87 (config.velocity_filter_gain): the IMU prediction of the state velocity for this interval, in the
     *  convention of State::velocity; meaningful only if has_velocity_prediction (not on the initialization scan). */
    Eigen::Vector3d velocity_prediction = Eigen::Vector3d::Zero();
    bool has_velocity_prediction = false;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    double preprocess_time_ms = 0.0;
    double clip_time_ms = 0.0;
    double deskew_time_ms = 0.0;
    double downsample_time_ms = 0.0;
    double decoupled_preprocess_time_ms = 0.0;
    double map_deskew_time_ms = 0.0;
    cio_lio::map::DecoupledPreprocessResult::Timing decoupled_timing;
#endif
  };

#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  struct ICPDebugInfo {
    Nsec lidar_time{0};
    Sophus::SE3d initial_guess;
    Sophus::SE3d optimized_pose;
    Sophus::SE3d accepted_pose;
    bool accepted = false;
    double delta_norm = 0.0;
    /** Wall-clock time spent deskewing/clipping/downsampling the scan (ms), i.e.
     *  clip_time_ms + deskew_time_ms + downsample_time_ms. Investigation-only, Task 22. */
    double preprocess_time_ms = 0.0;
    /** Wall-clock time spent range-clipping the scan (ms). Investigation-only, Task 30. */
    double clip_time_ms = 0.0;
    /** Wall-clock time spent deskewing the scan (ms). Investigation-only, Task 30. */
    double deskew_time_ms = 0.0;
    /** Wall-clock time spent voxel-downsampling the scan (ms). Investigation-only, Task 30. */
    double downsample_time_ms = 0.0;
    /** Wall-clock time spent in the ICP registration loop (ms). Investigation-only, Task 22. */
    double icp_time_ms = 0.0;
    /** Wall-clock time spent updating the persistent map (add_points + remove_points_far_from_location +
     *  periodic release_unused_memory), i.e. the map.update() call after ICP. Investigation-only. */
    double map_update_time_ms = 0.0;
    /** Wall-clock time spent in DecoupledScanIndexer::compute() (base pass, deskew of the representatives, ICP
     *  regroup). Since Task 91 it is the only preprocessing path, so deskew_time_ms and downsample_time_ms stay 0.0
     *  (kept for the bench's CSV columns). Investigation-only. */
    double decoupled_preprocess_time_ms = 0.0;
    /** Task 44: how many points actually reached ICP this scan (pre.keypoints.size()) / how many
     *  reached the map (pre.filtered_frame.size()) -- directly comparable to glim's fixed
     *  random_downsample_target budget (see reports/phase_timing_benchmark.md's glim analysis).
     *  Published as plain counts (via Float64, like every other debug topic), not a rate. */
    double keypoints_count = 0.0;
    double filtered_frame_count = 0.0;
    /** Task 58: deskew of every clipped point for the map (the map_all_points option, removed in Task 91): 0.0,
     *  kept for the bench's CSV columns. */
    double map_deskew_time_ms = 0.0;
    /** Task 58: ICP iterations this scan. */
    int icp_iterations = 0;
    /** Task 58: phase timing of map.update() (BonxaiLocalMap::lastUpdateTiming()) and map size after it. */
    cio_lio::map::MapUpdateTiming map_timing;
    double map_cell_count = 0.0;
    /** Task 58: steps of DecoupledScanIndexer::compute() (decoupled path only). */
    cio_lio::map::DecoupledPreprocessResult::Timing decoupled_timing;
  };

  std::optional<ICPDebugInfo> last_debug_info;
#endif

  /** Pose covariance terms of the last scan (config.pose_cov). valid is false when the scan was not registered;
   *  lidar_state.pose_covariance then holds POSE_COV_CAP * I (lio.cpp). */
  PoseCovarianceTerms last_pose_cov;

  /** Task 80, diagnostics (cio_lio_bench map_poses:=): when set, the next map update inserts the scan at this pose
   *  instead of the estimated one, and clears it; it is cleared after every scan, whether the map was updated or
   *  not. The estimate, its prediction and the ICP are unchanged, so the map can be built from ground truth while the
   *  LIO keeps estimating (an "oracle" map that does not drift). Empty by default. Single-threaded use only: set it
   *  before register_scan(), with no preprocess() of a later scan running concurrently. */
  std::optional<Sophus::SE3d> map_pose_override;

  /** Task 83, diagnostics: whether the last scan entered the map (false for a scan held back by
   *  map_update_min_translation / map_update_min_rotation or not registered). */
  bool last_scan_mapped = false;

  /** IMU bias estimates when initialization is enabled. */
  ImuBias imu_bias;

  /** IMU measurement statistics since last LiDAR frame. */
  IntervalStats interval_stats;

  explicit BasicLIO(const Config& config_);

  /** Add an IMU measurement expressed in the base frame. */
  void add_imu_measurement(const ImuControl& base_imu);
  /** Start-up attitude and body-frame velocity for a sequence that does not begin at rest; only
   *  effective before the first LiDAR scan. */
  void setInitialState(const Sophus::SO3d& attitude, const Eigen::Vector3d& velocity_body);

  /** Reset all internal LIO state (map, pose/velocity states, biases, buffers, drift windows)
   *  to freshly constructed state so the instance can restart without reallocation. */
  void reset();

  /** Diagnostics only (ThreadedNode's stall watchdog): whether the internal state mutex could be taken right
   *  now. Uses try_lock, so it never blocks; the answer may be stale by the time it is read. */
  bool stateMutexFree();
  /** Diagnostics only: the state mutex's address, to match it against the futex a blocked thread waits on. */
  const void* stateMutexAddress() const { return &_state_mutex; }

  /** Task 93: threads of this instance's TBB arena (config.max_num_threads, or TBB's default for 0). */
  int threadCount() const { return m_arena.max_concurrency(); }

  /**
   * Add an IMU measurement expressed in the IMU frame and transform it
   * to the base frame using the given extrinsic calibration.
   * @param extrinsic_imu2base Extrinsic transform from IMU to base frame.
   * @param raw_imu Raw IMU measurement.
   */
  void add_imu_measurement(const Sophus::SE3d& extrinsic_imu2base, const ImuControl& raw_imu);

  /**
   * Register a LiDAR scan, applying deskewing based on the initial motion guess
   * and clipping points beyond valid range.
   * @param scan Input raw point cloud.
   * @param timestamps Absolute timestamps corresponding to each scan point.
   * @return Deskewed and clipped point cloud.
   */
  Vector3dVector register_scan(const Vector3dVector& scan, const TimestampVector& timestamps);

  /**
   * Register a LiDAR scan for which the extrinsic calibration from lidar to base
   * has already been applied.
   * @param extrinsic_lidar2base Extrinsic from lidar to base frame.
   * @param scan Input raw point cloud.
   * @param timestamps Absolute timestamps corresponding to each scan point.
   * @return Deskewed and clipped scan in the original lidar frame.
   */
  Vector3dVector register_scan(const Sophus::SE3d& extrinsic_lidar2base,
                               const Vector3dVector& scan,
                               const TimestampVector& timestamps);

  /**
   * Task 34: first half of register_scan() -- clip/downsample/deskew (or, for the one-time first scan, the full
   * bootstrap path including its own map seeding), without touching the map or committing any pose beyond what
   * bootstrap itself commits. Exists so a caller (e.g. cio_lio_ros::ThreadedNode) can run this on a dedicated
   * worker thread decoupled from align_and_update().
   *
   * Concurrency contract: preprocess() for scan N+1 may be called from a *different* thread while
   * align_and_update() for scan N runs. It then waits until align_and_update() has committed the state of scan N
   * (before that scan's map update), so it always starts from the state of scan N, exactly as register_scan() would
   * (Task 95: without the wait it started from the state of N-1 with only the IMU samples of N..N+1, which made the
   * offline node diverge). What still overlaps is the clip/downsample/deskew of N+1 with the map update of N. Not
   * safe to call preprocess() concurrently with itself, or align_and_update() concurrently with itself -- each
   * phase must still be invoked strictly in scan order by a single caller (thread), and every frame preprocess()
   * returns must reach align_and_update(): a second preprocess() on the same thread before that would wait forever.
   * register_scan() below calls both phases back-to-back on one thread, so it never waits (tests, the bench,
   * online_imu_rate_node).
   * @param scan Input raw point cloud.
   * @param timestamps Absolute timestamps corresponding to each scan point.
   * @param stop Ends the wait for the previous scan's commit: preprocess() then throws PreprocessCancelled. A
   *             pipelined caller passes its worker thread's stop token, so that it can shut down while a frame it
   *             already handed over will never be aligned.
   * @return Preprocessed frame to pass to align_and_update().
   */
  PreprocessedFrame preprocess(const Vector3dVector& scan, const TimestampVector& timestamps,
                               const std::stop_token& stop = {});

  /** Extrinsic-transforming overload of preprocess(): transforms raw points from lidar frame
   *  to base frame using extrinsic_lidar2base before clipping, deskewing, and downsampling. */
  PreprocessedFrame preprocess(const Sophus::SE3d& extrinsic_lidar2base,
                               const Vector3dVector& scan,
                               const TimestampVector& timestamps,
                               const std::stop_token& stop = {});

  /**
   * Task 34: second half of register_scan() -- ICP alignment against the current map (skipped if the map is
   * still empty), pose-delta gating, lidar_state/imu_state/poses_with_timestamps commit, and the map update. A
   * no-op passthrough when pre.bootstrap is true (preprocess() already did everything for that one-time case).
   * See preprocess()'s doc comment for the concurrency contract.
   * @param pre Output of a matching preprocess() call for the same scan.
   * @return Deskewed and clipped point cloud (same value as pre.filtered_frame).
   */
  Vector3dVector align_and_update(const PreprocessedFrame& pre);

  /** Sequence of registered scan poses with corresponding timestamps. */
  std::vector<std::pair<Nsec, Sophus::SE3d>> poses_with_timestamps;

  /** Base-frame state propagated from IMU measurements. Runs ahead of `lidar_state` between scans; reset to the
   *  optimized lidar pose after each successful registration. Used for gravity compensation and for publishing
   *  IMU-rate odometry from the ROS wrapper.
   */
  State imu_state;

private:
  /**
   * Initialize internal odometry state using the given lidar timestamp.
   * @param lidar_time Current lidar timestamp.
   */
  void initialize(const Nsec lidar_time);

  /** First-scan path: stamps state, optionally seeds the map, logs the pose. */
  Vector3dVector bootstrap_first_scan(const Vector3dVector& scan, const Nsec current_lidar_time);

  /** Add an IMU measurement already expressed in base frame (caller must hold _state_mutex). */
  void add_imu_measurement_locked(const ImuControl& base_imu);

  /** True if odometry initialization has been completed. */
  bool _initialized = false;
  bool m_warned_skip_till_first_lidar = false;
  bool m_warned_imu_too_close = false;

  /** Timestamp of the most recent real IMU measurement. */
  Nsec _last_real_imu_time{0};

  /** Angular velocity of last true IMU measurement expressed in base frame. */
  Eigen::Vector3d _last_real_base_imu_ang_vel = Eigen::Vector3d::Zero();

  /** Task 34: guards the scan-to-scan scalar/State members that preprocess()/add_imu_measurement() and
   *  align_and_update() touch from different threads in the pipelined-caller pattern (lidar_state, imu_state,
   *  interval_stats, poses_with_timestamps, last_debug_info) -- held only briefly around those reads/writes,
   *  never around the expensive point-cloud work or ICP/map update, which never touch this state. Never
   *  contended in single-threaded/synchronous use
   *  (tests, offline determinism via register_scan()). Does NOT guard `map` -- align_and_update() is the only
   *  phase that touches it, so no new synchronization is needed there beyond BaseNode::local_map_mutex. */
  std::mutex _state_mutex;

  /** Task 95: true from preprocess() returning a (non-bootstrap) frame until align_and_update() of that frame commits
   *  its state (or leaves before the commit, on an exception). The next preprocess() waits on m_commit_condition
   *  while it is set. Both guarded by _state_mutex. */
  bool m_frame_in_flight{false};
  std::condition_variable_any m_commit_condition;
  /** Task 95: clears m_frame_in_flight and wakes a preprocess() waiting for it. */
  void releaseFrame();

  /** Pose covariance L5 (Task 72): drift windows over the last pose_cov_window_short / _long scans, fed with
   *  lidar_state.pose_covariance under _state_mutex; off (D = 0) unless pose_cov. */
  PoseCovWindow m_drift_short;
  PoseCovWindow m_drift_long;
  /** Pose covariance I3 (Task 73): the cell of each keypoint in the ICP's last iteration, reused by the covariance
   *  pass instead of a new search; kept as a member so its storage is reused. */
  std::vector<const CellType*> m_icp_cells;
  /** Task 83: map pose of the last scan that entered the map, for the viewpoint gate. */
  std::optional<Sophus::SE3d> m_last_map_pose;
  /** Task 83: whether a scan registered at map_pose enters the map under the viewpoint gate. */
  bool newViewpoint(const Sophus::SE3d& map_pose) const;

  /** Task 45: raw IMU samples accumulated since the last LiDAR scan, populated by
   *  add_imu_measurement() alongside interval_stats, replayed by integrate_dense() in
   *  preprocess() to build the dense IMU-rate trajectory for the initial guess and
   *  deskewing. Reset alongside interval_stats at the same point in preprocess(). Never
   *  touched concurrently -- preprocess() is documented as unsafe to call concurrently
   *  with itself, so this persistent scratch member (like m_decoupled_indexer below)
   *  needs no separate synchronization beyond that existing contract. */
  ImuSampleBuffer imu_sample_buffer;

  /** Task 45: dense IMU-rate trajectory computed once per scan by preprocess() (via
   *  integrate_dense()), consumed by preprocess_body's relative_pose_at_time functor for
   *  deskewing. Persistent scratch member reused via reset(), same rationale as
   *  imu_sample_buffer above. */
  DenseTrajectoryBuffer dense_traj_buffer;

  /** The scan preprocessing (base pass at preprocess_voxel_size, deskew, ICP regroup). Owns its own reusable
   *  scratch buffers, so it must persist across calls rather than being constructed per-scan. */
  DecoupledScanIndexer m_decoupled_indexer;

  /** Task 93: this instance's TBB arena, config.max_num_threads wide (0: TBB's default). The ICP, the pose covariance
   *  and the map update run in it, so two LIO in one process each keep their own thread count (it used to be a
   *  process-wide tbb::global_control set by the first instance). */
  tbb::task_arena m_arena;
    };

  extern template class BasicLIO<CovarianceInformedCell>;
  /** The odometry with the map A cells, the one cio_lio ships (node, bench, Python). */
  using LIO = BasicLIO<CovarianceInformedCell>;

  /** The map's own Bonxai grid resolution: config.voxel_size. Used at map construction time (LIO::LIO()). */
  double effective_voxel_size(const LIOConfig& config);

  /** The ICP keypoint resolution, config.preprocess_voxel_size * config.icp_voxel_multiplier; also the largest
   *  correspondence distance of the ICP. */
  double effective_scan_voxel_size(const LIOConfig& config);
} // namespace cio_lio::core