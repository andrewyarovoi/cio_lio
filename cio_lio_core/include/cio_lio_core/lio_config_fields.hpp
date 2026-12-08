// Copyright (c) 2026 Jacopo Cioni.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance
// with the License. You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software distributed under the License is distributed
// on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for
// the specific language governing permissions and limitations under the License.

#pragma once

#include "cio_lio_core/lio.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <string_view>

// TASK.md Task 91: the one table of the LIO::Config parameters. The ROS node (declare_parameter with a descriptor),
// the bench (key:=value setters), the config.json dump and the Python bindings are all generated from it, and
// LIO::Config::validate() checks its ranges: a new parameter is a field of LIO::Config plus one line here.

namespace cio_lio::core {

/** Who is expected to set a parameter (TASK.md Task 92). */
enum class ParameterLevel : std::uint8_t {
  PLATFORM,     // fixed by the sensor and the vehicle: set it for every new platform
  TUNING,       // resolution, safety valve, cost: change it to adapt to a sensor or an environment
  EXPERT,       // cell model, map gate, covariance model: the standard value comes from the benchmarks
  EXPERIMENTAL  // off in the standard, or read only by the bench
};

constexpr std::string_view toString(ParameterLevel level) {
  switch (level) {
  case ParameterLevel::PLATFORM:
    return "platform";
  case ParameterLevel::TUNING:
    return "tuning";
  case ParameterLevel::EXPERT:
    return "expert";
  case ParameterLevel::EXPERIMENTAL:
    return "experimental";
  }
  return "unknown";
}

/** One LIO::Config field: its name (the same in the ROS node, the bench and Python), the member, its level, a one-
 *  line description, and the admitted closed range [min, max] (unused for bool). The strings are literals, so their
 *  data() is null-terminated. */
template <typename T>
struct ConfigField {
  std::string_view name;
  T LIOConfig::*member;
  ParameterLevel level;
  std::string_view description;
  T min{};
  T max{};
};

/** Calls visit(field) for every LIO::Config field, in a fixed order (platform, tuning, expert, experimental), with
 *  field a ConfigField<bool>, ConfigField<int> or ConfigField<double>. */
template <typename Visitor>
void visitConfigFields(Visitor&& visit) {
  using Config = LIOConfig;
  constexpr auto PLATFORM = ParameterLevel::PLATFORM;
  constexpr auto TUNING = ParameterLevel::TUNING;
  constexpr auto EXPERT = ParameterLevel::EXPERT;
  constexpr auto EXPERIMENTAL = ParameterLevel::EXPERIMENTAL;

  // --- platform ---
  visit(ConfigField<bool>{"deskew", &Config::deskew, PLATFORM,
                          "Undistort each scan with the per-point timestamps; off when the LiDAR has none (every point "
                          "then takes the message time).",
                          false, true});
  visit(ConfigField<double>{"min_range", &Config::min_range, PLATFORM,
                            "Points closer than this [m] to the base_frame origin are dropped (vehicle, operator).",
                            0.0, 1000.0});
  visit(ConfigField<double>{"max_range", &Config::max_range, PLATFORM,
                            "Points farther than this [m] from the base_frame origin are dropped; also the radius of "
                            "the local map (farther cells are removed).",
                            0.1, 1000.0});
  visit(ConfigField<bool>{"initialization_phase", &Config::initialization_phase, PLATFORM,
                          "Estimate gravity direction and IMU biases from the IMU between the first two scans. Assumes "
                          "the platform is at rest; off: identity attitude and zero biases.",
                          false, true});
  visit(ConfigField<int>{"max_num_threads", &Config::max_num_threads, PLATFORM,
                         "Cap on the worker threads (TBB); 0 uses every core.", 0, 1024});
  visit(ConfigField<double>{"imu_gyro_noise_density", &Config::imu_gyro_noise_density, PLATFORM,
                            "Gyroscope white noise density [rad/s/sqrt(Hz)], from the datasheet; used only by the "
                            "IMU term (deskew) of the pose covariance.",
                            0.0, 1.0});
  visit(ConfigField<double>{"imu_acc_noise_density", &Config::imu_acc_noise_density, PLATFORM,
                            "Accelerometer white noise density [m/s^2/sqrt(Hz)], from the datasheet; used only by the "
                            "IMU term (deskew) of the pose covariance.",
                            0.0, 10.0});
  visit(ConfigField<double>{"imu_gyro_bias_sigma", &Config::imu_gyro_bias_sigma, PLATFORM,
                            "Gyroscope bias sigma [rad/s]; used only by the IMU term (deskew) of the pose covariance.",
                            0.0, 1.0});

  // --- tuning ---
  visit(ConfigField<double>{"voxel_size", &Config::voxel_size, TUNING,
                            "Side of the map cells [m]; each cell is a plane or a gaussian.", 0.01, 10.0});
  visit(ConfigField<double>{"preprocess_voxel_size", &Config::preprocess_voxel_size, TUNING,
                            "Base pass of the scan downsampling [m]: one deskewed point per voxel, fed to the map.",
                            0.01, 10.0});
  visit(ConfigField<int>{"icp_voxel_multiplier", &Config::icp_voxel_multiplier, TUNING,
                         "ICP keypoints every preprocess_voxel_size * icp_voxel_multiplier [m], also the largest "
                         "correspondence distance; lower it for sparse LiDARs or narrow spaces.",
                         1, 100});
  visit(ConfigField<double>{"max_pose_delta", &Config::max_pose_delta, TUNING,
                            "A registration moving the pose more than this [m] from the IMU prediction is rejected: "
                            "the prediction is kept and the scan does not enter the map (0 rejects every one).",
                            0.0, 100.0});
  visit(ConfigField<double>{"convergence_criterion", &Config::convergence_criterion, TUNING,
                            "The ICP stops when its step (m and rad) is below this; larger saves CPU at a small cost "
                            "in accuracy.",
                            1e-12, 1.0});
  visit(ConfigField<bool>{"pose_cov", &Config::pose_cov, TUNING,
                          "Compute the pose covariance (registration + IMU of the deskew + drift windows) and publish "
                          "it with the odometry; never changes the trajectory.",
                          false, true});
  visit(ConfigField<double>{"imu_integration_max_gap", &Config::imu_integration_max_gap, TUNING,
                            "Max LiDAR scan gap [s] for accelerometer position integration; larger gaps fall back "
                            "to constant-velocity position with IMU orientation (0 disables).",
                            0.0, 10.0});
  visit(ConfigField<double>{"min_lidar_dt", &Config::min_lidar_dt, TUNING,
                            "Minimum timestamp delta [s] between consecutive LiDAR scans; closer or out-of-order "
                            "scans are skipped (0 disables).",
                            0.0, 1.0});
  visit(ConfigField<double>{"max_lidar_gap", &Config::max_lidar_gap, TUNING,
                            "Maximum timestamp gap [s] between consecutive LiDAR scans before rejecting a scan.",
                            0.1, 60.0});

  // --- expert ---
  visit(ConfigField<double>{"residual_sigma", &Config::residual_sigma, EXPERT,
                            "Point noise [m] added to the spread of every cell: no cell is trusted more than this.",
                            1e-4, 1.0});
  visit(ConfigField<double>{"quad_n_cls", &Config::quad_n_cls, EXPERT,
                            "Thickness threshold [m]: a cell thicker than about this (smallest standard deviation) is "
                            "a gaussian, otherwise a candidate plane.",
                            0.0, 1.0});
  visit(ConfigField<double>{"quad_n_ratio", &Config::quad_n_ratio, EXPERT,
                            "A thin cell is a plane only if lambda1 > quad_n_ratio * lambda0 (wide as well as thin), "
                            "otherwise a gaussian; 0 disables the test.",
                            0.0, 1e4});
  visit(ConfigField<double>{"quad_n_robust", &Config::quad_n_robust, EXPERT,
                            "Scale k of the Geman-McClure weight on the Mahalanobis residual m, 1 / (1 + m^2/k^2)^2; 0 "
                            "disables it.",
                            0.0, 1e3});
  visit(ConfigField<int>{"map_min_scans", &Config::map_min_scans, EXPERT,
                         "Scans a cell must have received before it is an ICP correspondence.", 0, 1000000});
  visit(ConfigField<double>{"map_update_min_translation", &Config::map_update_min_translation, EXPERT,
                            "A registered scan enters the map only after moving this far [m] (or turning "
                            "map_update_min_rotation) since the last one that did; 0 disables.",
                            0.0, 100.0});
  visit(ConfigField<double>{"map_update_min_rotation", &Config::map_update_min_rotation, EXPERT,
                            "Or after turning this much [deg] since the last scan that entered the map; 0 disables.",
                            0.0, 180.0});
  visit(ConfigField<double>{"pose_cov_sigma", &Config::pose_cov_sigma, EXPERT,
                            "Point noise [m] of the registration covariance (not the ICP's residual_sigma): its scale "
                            "goes as the square of this.",
                            1e-4, 10.0});
  visit(ConfigField<double>{"pose_cov_dt_sigma", &Config::pose_cov_dt_sigma, EXPERT,
                            "Sigma [s] of the IMU-LiDAR time offset in the IMU term (deskew) of the pose covariance.",
                            0.0, 1.0});
  visit(ConfigField<double>{"min_imu_dt", &Config::min_imu_dt, EXPERT,
                            "Minimum timestamp delta [s] between consecutive IMU samples; closer or out-of-order "
                            "samples are skipped (0 disables).",
                            0.0, 0.1});
  visit(ConfigField<double>{"max_imu_dt", &Config::max_imu_dt, EXPERT,
                            "Maximum single-step IMU dt [s] for accelerometer/gyro integration; larger IMU gaps "
                            "coast without acceleration (0 disables).",
                            0.0, 5.0});
  visit(ConfigField<double>{"max_imu_accel", &Config::max_imu_accel, EXPERT,
                            "Maximum raw IMU acceleration norm [m/s^2]; larger spikes are dropped (0 disables).",
                            0.0, 1000.0});
  visit(ConfigField<double>{"max_imu_gyro", &Config::max_imu_gyro, EXPERT,
                            "Maximum raw IMU angular velocity norm [rad/s]; larger spikes are dropped (0 disables).",
                            0.0, 1000.0});

  // --- experimental ---
  visit(ConfigField<double>{"velocity_filter_gain", &Config::velocity_filter_gain, EXPERIMENTAL,
                            "Velocity of the state v_IMU + K (v_registered - v_IMU); 1 keeps the registered velocity "
                            "(no filter).",
                            0.0, 1.0});
  visit(ConfigField<bool>{"map_young_cell_fallback", &Config::map_young_cell_fallback, EXPERIMENTAL,
                          "When the ICP finds no active cell (start-up: cells younger than map_min_scans), register "
                          "against the young cells (at least one scan and 3 points) instead of keeping the IMU "
                          "prediction.",
                          false, true});
  visit(ConfigField<int>{"pose_cov_window_short", &Config::pose_cov_window_short, EXPERIMENTAL,
                         "Scans of the short drift window of the pose covariance; 0 disables it.", 0, 100000});
  visit(ConfigField<int>{"pose_cov_window_long", &Config::pose_cov_window_long, EXPERIMENTAL,
                         "Scans of the long drift window of the pose covariance; 0 disables it.", 0, 100000});
  visit(ConfigField<double>{"pose_cov_drift_trans", &Config::pose_cov_drift_trans, EXPERIMENTAL,
                            "Systematic translation drift per metre travelled [m/m] in the drift windows.", 0.0, 1.0});
  visit(ConfigField<double>{"pose_cov_drift_roll", &Config::pose_cov_drift_roll, EXPERIMENTAL,
                            "Systematic roll drift per metre travelled [rad/m] in the drift windows.", 0.0, 1.0});
  visit(ConfigField<double>{"pose_cov_drift_pitch", &Config::pose_cov_drift_pitch, EXPERIMENTAL,
                            "Systematic pitch drift per metre travelled [rad/m] in the drift windows.", 0.0, 1.0});
  visit(ConfigField<double>{"pose_cov_drift_yaw", &Config::pose_cov_drift_yaw, EXPERIMENTAL,
                            "Systematic yaw drift per metre travelled [rad/m] in the drift windows.", 0.0, 1.0});
}

/** Task 91: a LIO::Config option removed because the standard configuration fixed it. A configuration file written
 *  before Task 91 may still carry it: with the value the odometry now always uses it is ignored (with a warning), with
 *  another value it is an error, since the odometry would not do what the file asks. */
struct RemovedConfigField {
  std::string_view name;
  /** The value the odometry now always uses, as written in a YAML file; empty if the option no longer mattered in the
   *  standard configuration, so that any value is accepted. */
  std::string_view fixed_value;
  /** Checked only when the configuration turns pose_cov on (a level switch of the pose covariance). */
  bool only_with_pose_cov;
};

inline constexpr std::array<RemovedConfigField, 26> REMOVED_CONFIG_FIELDS{{
    {"max_points_per_voxel", "", false},
    {"scan_voxel_size", "", false},
    {"use_decoupled_downsampling", "true", false},
    {"deskew_time_bucket_eps", "", false},
    {"max_correspondence_distance_multiplier", "1.0", false},
    {"single_cell_search", "true", false},
    {"map_all_points", "false", false},
    {"map_scan_weight", "true", false},
    {"quad_n_floor", "true", false},
    {"levenberg_marquardt_damping", "20.0", false},
    {"icp_cycle_stop", "true", false},
    {"map_clip_every", "1", false},
    {"quad_n_cls_second", "0.0", false},
    {"velocity_end_of_interval", "true", false},
    {"use_first_wins_reduce", "false", false},
    {"max_iterations", "100", false},
    {"preprocess_num_threads", "", false},
    {"pose_cov_imu", "true", true},
    {"pose_cov_windows", "true", true},
    {"pose_cov_icp_associations", "true", true},
    {"pose_cov_debug", "", false},
    {"pose_cov_cap", "100.0", true},
    {"pose_cov_vel_sigma", "0.05", true},
    {"map_alignment_sector", "false", false},
    {"map_alignment_sector_scale", "", false},
    {"map_update_warmup_scans", "0", false},
}};

/** The removed option called name, or nullptr. */
const RemovedConfigField* findRemovedConfigField(std::string_view name);

/** What a configuration file carrying the removed option `field` with `value` (as text: true/false or a number)
 *  means, for a configuration whose pose_cov is `pose_cov`: an empty string when it can be ignored, otherwise the
 *  message of the error. */
std::string removedConfigFieldError(const RemovedConfigField& field, std::string_view value, bool pose_cov);

} // namespace cio_lio::core
