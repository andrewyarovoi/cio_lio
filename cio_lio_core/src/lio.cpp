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

#include "cio_lio_core/lio.hpp"
#include "cio_lio_map/bonxai_local_map.hpp"
#include "cio_lio_core/cloud_deskewing.hpp"
#include "cio_lio_core/imu_preintegration.hpp"
#include "cio_lio_core/lio_config_fields.hpp"
#include "cio_lio_core/preprocess_scan.hpp"
#include "cio_lio_core/profiler.hpp"
#include "cio_lio_map/util.hpp"
// other
#include <Eigen/Core>
#include <chrono>
#include <sophus/se3.hpp>
// tbb
#include <tbb/blocked_range.h>
#include <tbb/parallel_reduce.h>
#include <tbb/task_arena.h>
// stl
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <numbers>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>


namespace {
constexpr double EPSILON = 1e-8;
constexpr auto EPSILON_TIME = std::chrono::nanoseconds(10);
using namespace cio_lio::core;

// Task 91: values the standard configuration fixed, formerly LIOConfig options (TASK.md Task 91, step 0).
// Iteration cap of the ICP; since Task 59 it converges in 5-8 iterations on average.
constexpr std::size_t MAX_ICP_ITERATIONS = 100;
// Levenberg-Marquardt damping added to the diagonal of the (averaged) ICP system before each solve (2026-08-23;
// Task 63: 2 instead of 20 has no effect).
constexpr double LEVENBERG_MARQUARDT_DAMPING = 20.0;
// Variance of the pose directions a scan does not observe, and of every direction of a scan not registered.
constexpr double POSE_COV_CAP = 100.0;
// Pose covariance L1: sigma [m/s] of the start-of-scan velocity the deskew integrates from.
constexpr double POSE_COV_VELOCITY_SIGMA = 0.05;
// Representative of each voxel in the scan preprocessing: the point closest to the voxel centre.
constexpr ReduceStrategy REDUCE_STRATEGY = ReduceStrategy::ClosestToCenter;

inline void transform_points(const Sophus::SE3d& T, Vector3dVector& points) {
  std::transform(points.begin(), points.end(), points.begin(), [&](const auto& point) { return T * point; });
}

// deskew_scan() moved to cloud_deskewing.hpp (Task 47) so the windowed multi-scan registration's
// own per-scan deskewing can reuse it directly instead of duplicating it.

using LinearSystem = std::tuple<Eigen::Matrix6d, Eigen::Vector6d, double>;
using CountedLinearSystem = std::tuple<Eigen::Matrix6d, Eigen::Vector6d, double, int>;

// The configuration, once validate() has accepted it: LIO's first member is initialized from this, before the map.
const LIOConfig& validated(const LIOConfig& config) {
  config.validate();
  return config;
}

// The map configuration (resolution and clipping radius).
cio_lio::map::localMapConfiguration configure_map(const LIOConfig& config) {
  return cio_lio::map::localMapConfiguration{.voxel_size = effective_voxel_size(config),
                                             .clipping_distance = config.max_range};
}

// Task 93: the model parameters of this LIO's cells, held by its map (they used to be process-wide).
cio_lio::map::CellModelConfig cell_model_config(const LIOConfig& config) {
  cio_lio::map::CellModelConfig cell;
  cell.residual_sigma = config.residual_sigma;
  cell.quad_n_cls = config.quad_n_cls;
  cell.quad_n_ratio = config.quad_n_ratio;
  cell.map_min_scans = config.map_min_scans;
  cell.robust_scale = config.quad_n_robust;
  cell.young_model = config.map_young_cell_fallback;
  return cell;
}

// Task 75: sigma per metre of the windows' systematic drift, [translation; roll, pitch, yaw] (PoseCovWindow).
Eigen::Vector6d drift_rates(const LIOConfig& config) {
  Eigen::Vector6d rates;
  rates << config.pose_cov_drift_trans, config.pose_cov_drift_trans, config.pose_cov_drift_trans,
      config.pose_cov_drift_roll, config.pose_cov_drift_pitch, config.pose_cov_drift_yaw;
  return rates;
}

// Task 73 (I3): a non-null `cells` (one entry per point of `frame`) receives the cell each point was associated
// with in this iteration, nullptr where it had none; the system is the same either way. Task 97: `selection` says
// whether young cells are correspondences too.
template <typename CellType>
CountedLinearSystem build_icp_linear_system(const Sophus::SE3d& current_pose,
                                     const cio_lio::core::Vector3dVector& frame,
                                     const cio_lio::core::BonxaiLocalMap<CellType>& voxel_map,
                                     const double& max_correspondence_distance,
                                     std::vector<const CellType*>* cells = nullptr,
                                     cio_lio::map::CellSelection selection = cio_lio::map::CellSelection::ACTIVE) {
  // Task: the correspondence count used to travel as a std::atomic<int>, incremented once per
  // in-range point from every TBB worker -- a single shared cache line contended by all threads on
  // the hot per-point path. It's folded into the reduction tuple instead: each range/thread accumulates
  // its own local count (via the same std::transform_reduce/parallel_reduce combine that already
  // privatizes H/b/chi per range), and counts are only summed across ranges at TBB's own merge step
  // (O(log ranges), not O(points)) -- no atomic, no cross-core contention.
  using ReducedSystem = std::tuple<Eigen::Matrix6d, Eigen::Vector6d, double, int>;
  auto linear_system_reduce = [](ReducedSystem lhs, const ReducedSystem& rhs) {
    auto& [lhs_H, lhs_b, lhs_chi, lhs_n] = lhs;
    const auto& [rhs_H, rhs_b, rhs_chi, rhs_n] = rhs;
    lhs_H += rhs_H;
    lhs_b += rhs_b;
    lhs_chi += rhs_chi;
    lhs_n += rhs_n;
    return lhs;
  };

  // The only parallel part
  const Eigen::Matrix3d rotation = current_pose.rotationMatrix();
  const Eigen::Vector3d translation = current_pose.translation();
  using points_iterator = std::vector<Eigen::Vector3d>::const_iterator;
  const auto& [H_icp, b_icp, chi_icp, num_correspondences] = tbb::parallel_reduce(
      // Range
      tbb::blocked_range<points_iterator>{frame.cbegin(), frame.cend()},
      // Identity
      ReducedSystem(Eigen::Matrix6d::Zero(), Eigen::Vector6d::Zero(), 0.0, 0),
      // 1st Lambda: Parallel computation
      [&](const tbb::blocked_range<points_iterator>& r, ReducedSystem J) -> ReducedSystem {
        // Task 37: one accessor per TBB range, reused across every point in it, instead of one per
        // point -- lets Bonxai's ConstAccessor node-cache actually do its job across spatially-coherent
        // consecutive queries instead of starting cold on every single point.
        auto accessor = voxel_map.create_const_accessor();
        auto& [acc_H, acc_b, acc_chi, acc_n] = J;
        for (auto it = r.begin(); it != r.end(); ++it) {
          const auto& point = *it;
          LinearSystem ls;
          double closest_distance = 0.0;
          const CellType* cell = nullptr;
          const bool found = voxel_map.get_closest_neighbor(accessor, point, rotation, translation, ls,
                                                            closest_distance, cells ? &cell : nullptr, selection);
          const bool valid = found && closest_distance < max_correspondence_distance;
          if (cells != nullptr) {
            // Written by index: no two ranges touch the same entry.
            (*cells)[static_cast<std::size_t>(&point - frame.data())] = valid ? cell : nullptr;
          }
          if (valid) {
            const auto& [H, b, chi] = ls;
            acc_H += H;
            acc_b += b;
            acc_chi += chi;
            ++acc_n;
          }
        }
        return J;
      },
      // 2nd Lambda: Parallel reduction of the private Jacobians
      linear_system_reduce);

  if (num_correspondences == 0) {
    return {Eigen::Matrix6d::Zero(), Eigen::Vector6d::Zero(), 0.0, 0};
  }

  return {H_icp / num_correspondences, b_icp / num_correspondences, 0.5 * chi_icp, num_correspondences};
}

constexpr double CYCLE_STEP_THRESHOLD = 1e-3;
constexpr double CYCLE_OPPOSITE_COSINE = -0.9;

// Task 73 (I3): a non-null `cells` ends up with the associations of the last iteration (see
// build_icp_linear_system), all nullptr if the map offered none.
template <typename CellType>
Sophus::SE3d icp(const Vector3dVector& frame,
                 const BonxaiLocalMap<CellType>& voxel_map,
                 const Sophus::SE3d& initial_guess,
                 const LIOConfig& config,
                 int& iterations,
                 std::vector<const CellType*>* cells = nullptr) {
  if (cells != nullptr) {
    cells->assign(frame.size(), nullptr);
  }
  iterations = 0;
  // The largest correspondence distance is the ICP resolution itself (Task 44: a fixed distance in metres starves
  // the ICP of correspondences once the keypoints are coarser than it; the multiplier, always 1, was removed in
  // Task 91). With the single-cell search the point and the cell mean share a map voxel, so at the standard 0.5 m
  // voxels and 1 m ICP resolution the threshold never cuts.
  const double max_correspondence_distance = effective_scan_voxel_size(config);

  Sophus::SE3d current_pose = initial_guess;
  Eigen::Vector6d previous_dx = Eigen::Vector6d::Zero();
  auto selection = cio_lio::map::CellSelection::ACTIVE;

  for (std::size_t i = 0; i < MAX_ICP_ITERATIONS; ++i) {
    ++iterations;
    auto system = build_icp_linear_system(current_pose, frame, voxel_map, max_correspondence_distance, cells, selection);
    if (std::get<3>(system) == 0 && i == 0 && config.map_young_cell_fallback) {
      // Task 97: no active cell at all (start-up) -- register against the young cells for this scan.
      selection = cio_lio::map::CellSelection::ACTIVE_OR_YOUNG;
      system = build_icp_linear_system(current_pose, frame, voxel_map, max_correspondence_distance, cells, selection);
    }
    const auto& [H, b, chi, num_correspondences] = system;
    if (num_correspondences == 0) {
      // Cells stay inactive for their first map_min_scans scans, so right after start-up the map can
      // legitimately offer no correspondence -- keep the IMU prediction.
      break;
    }

    // Follow-up investigation (2026-08-23, user-requested): fixed LM damping on H's diagonal, for the occasional
    // poorly-conditioned system (sparse or nearly planar correspondences); H is averaged over the correspondences.
    const Eigen::Matrix6d H_damped = H + LEVENBERG_MARQUARDT_DAMPING * Eigen::Matrix6d::Identity();
    const Eigen::Vector6d dx = H_damped.ldlt().solve(-b);
    // cio_lio_step.md §2.4: two consecutive, nearly opposite small steps are a 2-cycle -- stop half way.
    const bool is_cycle = i > 0 && dx.norm() < CYCLE_STEP_THRESHOLD &&
                          dx.dot(previous_dx) < CYCLE_OPPOSITE_COSINE * dx.norm() * previous_dx.norm();
    if (is_cycle) {
      current_pose = current_pose * Sophus::SE3d::exp(0.5 * dx);
      break;
    }
    previous_dx = dx;
    // Follow-up investigation (2026-08-23, user-requested): RIGHT (body-frame) perturbation update,
    // pairing build_icp_linear_system()'s new J = [R, -R*hat(point_local)] Jacobian (see
    // CovarianceInformedCell::get_contribution()'s doc comment) -- was `Sophus::SE3d::exp(dx) *
    // current_pose` (LEFT/world-frame), which is what the OLD `J = [I, -hat(point_world)]` Jacobian
    // paired with.
    current_pose = current_pose * Sophus::SE3d::exp(dx);

    if (dx.norm() < config.convergence_criterion || i == (MAX_ICP_ITERATIONS - 1)) {
      // TODO: proper debug logging
      // std::cout << "iter " << i << ", chi: " << chi << ", num_assoc: " << correspondences.size() << "\n";
      break;
    }
  }
  return current_pose;
}

inline Sophus::SO3d align_accel_to_z_world(const Eigen::Vector3d& accel) {
  //  unobservable in the gravity direction, and the z in R.log() will always be 0
  const Eigen::Vector3d z_world = {0.0, 0.0, 1.0};
  const Eigen::Quaterniond quat_accel = Eigen::Quaterniond::FromTwoVectors(accel, z_world);
  return Sophus::SO3d(quat_accel);
}
} // namespace

// ==========================
//   actual LIO class stuff
// ==========================

namespace cio_lio::core {
    cio_lio::map::CellModelConfig CellConfigFor<CovarianceInformedCell>::make(const LIOConfig& config) {
    return cell_model_config(config);
    }

    const RemovedConfigField* findRemovedConfigField(std::string_view name) {
    const auto it = std::find_if(REMOVED_CONFIG_FIELDS.begin(), REMOVED_CONFIG_FIELDS.end(),
                                 [name](const RemovedConfigField& field) { return field.name == name; });
    return it == REMOVED_CONFIG_FIELDS.end() ? nullptr : &*it;
    }

    std::string removedConfigFieldError(const RemovedConfigField& field, std::string_view value, bool pose_cov) {
    if (field.fixed_value.empty() || (field.only_with_pose_cov && !pose_cov)) {
        return {};
    }
    const auto lowered = [](std::string_view text) {
        std::string result(text);
        std::transform(result.begin(), result.end(), result.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return result;
    };
    const std::string fixed = lowered(field.fixed_value);
    const std::string given = lowered(value);
    bool same = false;
    if (fixed == "true" || fixed == "false") {
        same = (fixed == "true") == (given == "true" || given == "1");
        same = same && (given == "true" || given == "false" || given == "1" || given == "0");
    } else {
        // Numbers: compared as numbers (1, 1.0 and 1.000000 are the same value).
        char* end = nullptr;
        const double given_number = std::strtod(given.c_str(), &end);
        same = end != given.c_str() && *end == '\0' && given_number == std::strtod(fixed.c_str(), nullptr);
    }
    if (same) {
        return {};
    }
    std::ostringstream message;
    message << "the option " << field.name << " was removed in Task 91 and cio_lio now always behaves as "
            << field.name << ": " << field.fixed_value << "; the configuration asks for " << value
            << ", which is no longer available (delete the key, or run the commit before Task 91)";
    return message.str();
    }

    void LIOConfig::validate() const {
    visitConfigFields([this](const auto& field) {
        const auto value = this->*field.member;
        if constexpr (!std::is_same_v<std::remove_cv_t<decltype(value)>, bool>) {
            // Written so that a NaN fails too.
            if (!(value >= field.min && value <= field.max)) {
                std::ostringstream message;
                message << "LIOConfig: " << field.name << " = " << value << " is outside [" << field.min << ", "
                        << field.max << "] (" << field.description << ")";
                throw std::invalid_argument(message.str());
            }
        }
    });
    if (!(min_range < max_range)) {
        std::ostringstream message;
        message << "LIOConfig: min_range (" << min_range << ") must be smaller than max_range (" << max_range << ")";
        throw std::invalid_argument(message.str());
    }
    }

    template <cio_lio::map::VoxelCellType CellType>
    BasicLIO<CellType>::BasicLIO(const Config& config_)
        : config(validated(config_)), map(configure_map(config_), CellConfigFor<CellType>::make(config_)),
          m_drift_short{config_.pose_cov ? config_.pose_cov_window_short : 0, drift_rates(config_)},
          m_drift_long{config_.pose_cov ? config_.pose_cov_window_long : 0, drift_rates(config_)},
          m_arena{config_.max_num_threads > 0 ? config_.max_num_threads : tbb::task_arena::automatic} {
    if constexpr (!std::is_same_v<CellType, CovarianceInformedCell>) {
        if (config.pose_cov) {
            throw std::invalid_argument("LIO::Config: pose_cov needs the CovarianceInformedCell interface (mean, "
                                        "information, icpWeight, thinnestDirection); set pose_cov false for this cell "
                                        "type");
        }
    }
    }
    // ==========================
    //          private
    // ==========================

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::initialize(const Nsec lidar_time) {
    if (interval_stats.imu_count == 0) {
        std::cerr << "[WARNING] Cannot initialize. No imu measurements received.\n";
        // lidar_state.time has the time from the previous lidar, which we didn't log if init_phase was on
        poses_with_timestamps.emplace_back(lidar_state.time, lidar_state.pose);
        _initialized = true;
        return;
    }

    const Eigen::Vector3d avg_accel = interval_stats.imu_acceleration_sum / interval_stats.imu_count;
    const Eigen::Vector3d avg_gyro = interval_stats.angular_velocity_sum / interval_stats.imu_count;

    const Sophus::SO3d initial_rotation = align_accel_to_z_world(avg_accel);
    lidar_state.pose.so3() = initial_rotation;
    imu_state = lidar_state;

    // lidar_state.time has the time from the previous lidar, which we didn't log if init_phase was on
    poses_with_timestamps.emplace_back(lidar_state.time, lidar_state.pose);

    // the pose for the current time gets logged at the end of register_scan in the typical fashion
    lidar_state.time = lidar_time;
    imu_state.time = lidar_time;

    const Eigen::Vector3d local_gravity = imu_state.pose.so3().inverse() * gravity();
    imu_bias.accelerometer = avg_accel + local_gravity;
    imu_bias.gyroscope = avg_gyro;

    _initialized = true;
    std::cout << "[INFO] Odometry map frame initialized using " << interval_stats.imu_count
                << " IMU measurements. Estimated initial rotation [se(3)] is " << imu_state.pose.so3().log().transpose()
                << "\n";
    std::cout << "[INFO] Estimated accel bias: " << imu_bias.accelerometer.transpose()
                << ", gyro bias: " << imu_bias.gyroscope.transpose() << "\n";
    }

    template <cio_lio::map::VoxelCellType CellType>
    Vector3dVector BasicLIO<CellType>::bootstrap_first_scan(const Vector3dVector& scan, const Nsec current_lidar_time) {
    lidar_state.time = current_lidar_time;
    imu_state = lidar_state;
    // Task 80: the oracle map's pose for this scan, if any (consumed here: align_and_update() skips the bootstrap).
    const Sophus::SE3d map_pose = map_pose_override.value_or(lidar_state.pose);
    map_pose_override.reset();
    // Task 83: the viewpoint gate starts from the scan that seeds the map (here unless initialization_phase).
    last_scan_mapped = !config.initialization_phase;
    if (last_scan_mapped) {
        m_last_map_pose = map_pose;
    }

    // No ICP against the empty map, so only the map input (the base pass, fine_points) is needed, not keypoints.
    Vector3dVector filtered_frame = clip_scan(scan, config);
    if (!config.initialization_phase) {
        const auto decoupled_result = m_decoupled_indexer.compute(filtered_frame, config.preprocess_voxel_size,
                                                                  config.icp_voxel_multiplier, REDUCE_STRATEGY);
        m_arena.execute([&] { map.update(decoupled_result.fine_points, map_pose); });
        std::cout << "[INFO] Odometry map frame initialized with first lidar scan.\n";
    }
    return filtered_frame;
    }

    // ==========================
    //          public
    // ==========================

    // ============================ imu ===============================

    template <cio_lio::map::VoxelCellType CellType>
    bool BasicLIO<CellType>::stateMutexFree() {
    std::unique_lock lock(_state_mutex, std::try_to_lock);
    return lock.owns_lock();
    }

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::setInitialState(const Sophus::SO3d& attitude, const Eigen::Vector3d& velocity_body) {
    std::lock_guard<std::mutex> lock(_state_mutex);
    if (lidar_state.time >= EPSILON_TIME) {
        return;
    }
    lidar_state.pose.so3() = attitude;
    lidar_state.velocity = velocity_body;
    imu_state = lidar_state;
    }

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::reset() {
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        map.clear();
        lidar_state = State{};
        imu_state = State{};
        imu_bias = ImuBias{};
        interval_stats.reset();
        poses_with_timestamps.clear();
        last_pose_cov = PoseCovarianceTerms{};
        map_pose_override.reset();
        last_scan_mapped = false;
        m_drift_short = PoseCovWindow(config.pose_cov ? config.pose_cov_window_short : 0, drift_rates(config));
        m_drift_long = PoseCovWindow(config.pose_cov ? config.pose_cov_window_long : 0, drift_rates(config));
        m_icp_cells.clear();
        m_last_map_pose.reset();
        imu_sample_buffer.reset();
        dense_traj_buffer.reset();
        _initialized = false;
        _last_real_imu_time = Nsec{0};
        _last_real_base_imu_ang_vel.setZero();
        m_frame_in_flight = false;
        m_warned_skip_till_first_lidar = false;
        m_warned_imu_too_close = false;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
        last_debug_info.reset();
#endif
    }
    m_commit_condition.notify_all();
    }

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::add_imu_measurement_locked(const ImuControl& base_imu) {
    if (lidar_state.time < EPSILON_TIME) {
        if (!m_warned_skip_till_first_lidar) {
        std::cerr << "[WARNING - ONCE] Skipping IMU, waiting for first LiDAR message.\n";
        m_warned_skip_till_first_lidar = true;
        }
        _last_real_imu_time = base_imu.time;
        _last_real_base_imu_ang_vel = base_imu.angular_velocity;
        return;
    }

    if (imu_state.time < EPSILON_TIME) {
        imu_state = lidar_state;
    }

    const double dt = to_seconds(base_imu.time - imu_state.time);

    if (dt <= 0.0) {
        // Out-of-order or duplicate IMU timestamp: skip instead of corrupting integration.
        std::cerr << "[WARNING] Received out-of-order or duplicate IMU message (dt=" << dt << "s). Skipping.\n";
        return;
    }

    if (config.min_imu_dt > 0.0 && dt < config.min_imu_dt) {
        return;
    }

    const Eigen::Vector3d unbiased_ang_vel = base_imu.angular_velocity - imu_bias.gyroscope;
    const Eigen::Vector3d unbiased_accel = base_imu.acceleration - imu_bias.accelerometer;

    const Eigen::Vector3d local_gravity = imu_state.pose.so3().inverse() * gravity();
    const Eigen::Vector3d compensated_accel = unbiased_accel + local_gravity;

    const double since_lidar = to_seconds(base_imu.time - lidar_state.time);
    const bool imu_gap_too_large = (config.max_imu_dt > 0.0 && dt > config.max_imu_dt);
    const bool lidar_gap_too_large =
        (config.imu_integration_max_gap > 0.0 && since_lidar > config.imu_integration_max_gap);

    if (lidar_gap_too_large || imu_gap_too_large) {
        // Safety filter: transition position to constant-velocity model; orientation still comes
        // from IMU gyroscopes unless this single IMU step itself exceeded max_imu_dt.
        const Sophus::SO3d prev_R = imu_state.pose.so3();
        imu_state.pose.translation() += prev_R * imu_state.velocity * dt;
        if (!imu_gap_too_large) {
            imu_state.pose.so3() = prev_R * Sophus::SO3d::exp(unbiased_ang_vel * dt);
            imu_state.angular_velocity = unbiased_ang_vel;
        }
        imu_state.time = base_imu.time;
    } else {
        // Normal IMU state update
        Eigen::Vector6d tau;
        tau.head<3>() = imu_state.velocity * dt + compensated_accel * square(dt) / 2;
        tau.tail<3>() = unbiased_ang_vel * dt;
        imu_state.pose = imu_state.pose * Sophus::SE3d::exp(tau);
        imu_state.velocity += compensated_accel * dt;
        imu_state.angular_velocity = unbiased_ang_vel;
        imu_state.time = base_imu.time;
    }

    interval_stats.update(unbiased_ang_vel, unbiased_accel, compensated_accel);

    // Task 45: raw (not yet bias-corrected -- integrate_step() subtracts imu_bias itself)
    // sample, replayed by integrate_dense() in preprocess(). Populated alongside, not
    // instead of, interval_stats above.
    imu_sample_buffer.push_back(base_imu);

    _last_real_imu_time = base_imu.time;
    _last_real_base_imu_ang_vel = base_imu.angular_velocity;
    }

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::add_imu_measurement(const ImuControl& base_imu) {
    if (!base_imu.acceleration.allFinite() || !base_imu.angular_velocity.allFinite()) {
        std::cerr << "[WARNING] Dropping IMU sample with non-finite values.\n";
        return;
    }
    if (config.max_imu_accel > 0.0 && base_imu.acceleration.norm() > config.max_imu_accel) {
        std::cerr << "[WARNING] Dropping IMU sample with excessive acceleration norm: "
                  << base_imu.acceleration.norm() << " m/s^2.\n";
        return;
    }
    if (config.max_imu_gyro > 0.0 && base_imu.angular_velocity.norm() > config.max_imu_gyro) {
        std::cerr << "[WARNING] Dropping IMU sample with excessive angular velocity norm: "
                  << base_imu.angular_velocity.norm() << " rad/s.\n";
        return;
    }
    // Task 34: guards lidar_state (read)/imu_state/interval_stats (read+write) -- also touched by
    // align_and_update()'s commit, possibly concurrently on another thread.
    std::lock_guard<std::mutex> lock(_state_mutex);
    add_imu_measurement_locked(base_imu);
    }

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::add_imu_measurement(const Sophus::SE3d& extrinsic_imu2base, const ImuControl& raw_imu) {
    if (!raw_imu.acceleration.allFinite() || !raw_imu.angular_velocity.allFinite()) {
        std::cerr << "[WARNING] Dropping IMU sample with non-finite values.\n";
        return;
    }
    if (config.max_imu_accel > 0.0 && raw_imu.acceleration.norm() > config.max_imu_accel) {
        std::cerr << "[WARNING] Dropping IMU sample with excessive acceleration norm: "
                  << raw_imu.acceleration.norm() << " m/s^2.\n";
        return;
    }
    if (config.max_imu_gyro > 0.0 && raw_imu.angular_velocity.norm() > config.max_imu_gyro) {
        std::cerr << "[WARNING] Dropping IMU sample with excessive angular velocity norm: "
                  << raw_imu.angular_velocity.norm() << " rad/s.\n";
        return;
    }

    std::lock_guard<std::mutex> lock(_state_mutex);
    if (extrinsic_imu2base.log().norm() < EPSILON) {
        add_imu_measurement_locked(raw_imu);
        return;
    }

    const Sophus::SO3d& extrinsic_rotation = extrinsic_imu2base.so3();
    if (_last_real_imu_time < EPSILON_TIME) {
        // skip IMU message as we need a previous imu time for extrinsic compensation
        _last_real_imu_time = raw_imu.time;
        _last_real_base_imu_ang_vel = extrinsic_rotation * raw_imu.angular_velocity;
        return;
    }

    const Nsec dt = raw_imu.time - _last_real_imu_time;
    if (dt <= Nsec{0}) {
        std::cerr << "[WARNING] Received out-of-order or duplicate IMU message. Skipping.\n";
        return;
    }
    if (config.min_imu_dt > 0.0 && to_seconds(dt) < config.min_imu_dt) {
        return;
    }

    // accounting for the transport-rate
    ImuControl base_imu = raw_imu;
    base_imu.angular_velocity = extrinsic_rotation * raw_imu.angular_velocity;

    const Eigen::Vector3d& lever_arm = -1 * extrinsic_imu2base.translation();

    const Eigen::Vector3d angular_acceleration = std::invoke([&]() -> Eigen::Vector3d {
        if (dt < std::chrono::microseconds(200)) {
        // if dt is less than the equivalent of a 5000 Hz imu, assuming zero ang accel,
        // causes numerical issues otherwise
        if (!m_warned_imu_too_close) {
            std::cerr << "[WARNING - ONCE] Received IMU message with a very short delta to previous IMU message. Ignoring "
                        "all such angular acceleration terms.\n";
            m_warned_imu_too_close = true;
        }
        return Eigen::Vector3d::Zero();
        } else {
        const Eigen::Vector3d angular_acceleration =
            (base_imu.angular_velocity - _last_real_base_imu_ang_vel) / to_seconds(dt);
        return angular_acceleration;
        }
    });

    base_imu.acceleration = extrinsic_rotation * raw_imu.acceleration + angular_acceleration.cross(lever_arm) +
                            base_imu.angular_velocity.cross(base_imu.angular_velocity.cross(lever_arm));

    add_imu_measurement_locked(base_imu);
    }

    // ============================ lidar ===============================

    template <cio_lio::map::VoxelCellType CellType>
    typename BasicLIO<CellType>::PreprocessedFrame BasicLIO<CellType>::preprocess(
        const Sophus::SE3d& extrinsic_lidar2base,
        const Vector3dVector& scan,
        const TimestampVector& timestamps,
        const std::stop_token& stop) {
    if (extrinsic_lidar2base.log().norm() < EPSILON) {
        return preprocess(scan, timestamps, stop);
    }
    Vector3dVector transformed_scan(scan.size());
    const Eigen::Matrix3d rotation = extrinsic_lidar2base.rotationMatrix();
    const Eigen::Vector3d translation = extrinsic_lidar2base.translation();
    std::transform(scan.cbegin(), scan.cend(), transformed_scan.begin(),
                   [&](const Eigen::Vector3d& p) { return rotation * p + translation; });
    return preprocess(transformed_scan, timestamps, stop);
    }

    template <cio_lio::map::VoxelCellType CellType>
    typename BasicLIO<CellType>::PreprocessedFrame BasicLIO<CellType>::preprocess(const Vector3dVector& scan, const TimestampVector& timestamps,
                                                                                 const std::stop_token& stop) {
    if (timestamps.empty()) {
        throw std::invalid_argument("LIO::preprocess: timestamps must not be empty.");
    }
    if (scan.size() != timestamps.size()) {
        throw std::invalid_argument("LIO::preprocess: scan and timestamps size mismatch.");
    }
    const auto [min_ts_it, max_ts_it] = std::minmax_element(timestamps.cbegin(), timestamps.cend());
    const Nsec min_lidar_time = *min_ts_it;
    const Nsec current_lidar_time = *max_ts_it;

    Sophus::SE3d initial_guess;
    State scan_state;
    ScanImuStatistics imu_statistics;
    Eigen::Vector3d velocity_end_offset = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_prediction = Eigen::Vector3d::Zero();
    bool has_velocity_prediction = false;
    {
        // Task 34: guards lidar_state/interval_stats -- the scan-to-scan state also written by
        // align_and_update() for a previous scan, possibly
        // concurrently on another thread. Held only for this snapshot-and-update, never for the point-cloud
        // work below. Task 45 also guards imu_sample_buffer/dense_traj_buffer here, same rationale.
        std::unique_lock<std::mutex> lock(_state_mutex);
        // Task 95: the snapshot below must be the state committed by align_and_update() of the previous scan.
        if (!m_commit_condition.wait(lock, stop, [this] { return !m_frame_in_flight; })) {
            throw PreprocessCancelled("LIO::preprocess: stopped while waiting for the previous scan's commit.");
        }

        if (lidar_state.time < EPSILON_TIME) {
            const auto filtered_scan = bootstrap_first_scan(scan, current_lidar_time);
            // Task 95: with the initialization phase this pose is logged by initialize() at the next scan, with the
            // initial attitude (as in RKO-LIO); logging it here too gave the first time twice.
            if (!config.initialization_phase && poses_with_timestamps.empty()) {
                poses_with_timestamps.emplace_back(lidar_state.time, lidar_state.pose);
            }
            PreprocessedFrame bootstrap_pre;
            bootstrap_pre.bootstrap = true;
            bootstrap_pre.current_lidar_time = current_lidar_time;
            bootstrap_pre.filtered_frame = filtered_scan;
            return bootstrap_pre;
        }

        const double scan_dt = to_seconds(current_lidar_time - lidar_state.time);
        if (scan_dt <= 0.0) {
            throw std::invalid_argument("Received out-of-order or duplicate LiDAR scan (dt=" +
                                        std::to_string(scan_dt) + "s).");
        }
        if (config.min_lidar_dt > 0.0 && scan_dt < config.min_lidar_dt) {
            throw std::invalid_argument("Received LiDAR scan too close to previous scan (dt=" +
                                        std::to_string(scan_dt) + "s < min_lidar_dt=" +
                                        std::to_string(config.min_lidar_dt) + "s).");
        }
        if (scan_dt > config.max_lidar_gap) {
            throw std::invalid_argument("Received LiDAR scan with " + std::to_string(scan_dt) +
                                        " seconds delta to previous scan (max_lidar_gap=" +
                                        std::to_string(config.max_lidar_gap) + "s).");
        }

        // Task 45: on-manifold IMU preintegration replaces the previous single
        // constant-average model (motion_priors_from_imu()/relative_motion()) -- replays
        // imu_sample_buffer (raw samples accumulated since the last scan, populated in
        // add_imu_measurement()) through integrate_dense(), producing both the ICP
        // initial guess (the trajectory's last pose) and the dense per-sample trajectory
        // preprocess_body's relative_pose_at_time functor interpolates for deskewing.
        if (config.initialization_phase && !_initialized) {
            // assume static and
            initialize(current_lidar_time);
            initial_guess = lidar_state.pose;
            dense_traj_buffer.reset();
            dense_traj_buffer.push_back(to_seconds(lidar_state.time), lidar_state.pose);
        } else {
            if (imu_sample_buffer.empty()) {
                std::cerr << "[WARNING] No Imu measurements in interval to integrate. Assuming zero motion.\n";
            }
            const bool use_const_vel_pos =
                (config.imu_integration_max_gap > 0.0 && scan_dt > config.imu_integration_max_gap);
            if (use_const_vel_pos) {
                std::cerr << "[WARNING] LiDAR scan gap " << scan_dt << "s exceeds imu_integration_max_gap="
                          << config.imu_integration_max_gap
                          << "s; using constant-velocity position model with IMU orientation.\n";
            }
            Eigen::Vector3d imu_end_velocity;
            integrate_dense(imu_sample_buffer, lidar_state.pose, lidar_state.velocity, lidar_state.time,
                            current_lidar_time, imu_bias, gravity(), dense_traj_buffer, &imu_end_velocity,
                            use_const_vel_pos, config.min_imu_dt, config.max_imu_dt);
            initial_guess = dense_traj_buffer.poses().back();
            if (!use_const_vel_pos && scan_dt > 0.0) {
                const Eigen::Vector3d imu_mean_velocity =
                    (lidar_state.pose.inverse() * initial_guess).log().head<3>() / scan_dt;
                // Task 83: same convention as the registered velocity in align_and_update(), applied to the IMU
                // prediction, so that a prediction the ICP keeps unchanged ends at the IMU's own end velocity.
                velocity_end_offset = imu_end_velocity - imu_mean_velocity;
                // Task 87: the IMU prediction of the velocity the state will hold, in the same convention.
                velocity_prediction = imu_end_velocity;
                has_velocity_prediction = true;
            }
        }
        scan_state = lidar_state;
        if (config.pose_cov) {
            imu_statistics = scanImuStatistics(imu_sample_buffer.samples(), min_lidar_time,
                                               current_lidar_time, imu_bias.accelerometer);
        }

        // Consumed just above (integrate_dense); reset now rather than
        // after ICP/map-update like before Task 34, so a preprocess() call for the next scan -- which may
        // run concurrently with align_and_update() for this one on another thread -- never reads IMU stats
        // meant for this scan.
        interval_stats.reset();
        imu_sample_buffer.reset();
    }

    // Task 34: everything from here on touches only by-value-captured locals (scan_state/config/scan/
    // timestamps) and this LIO's preprocessing scratch members (m_decoupled_indexer, dense_traj_buffer --
    // both exclusively touched by whichever single thread calls preprocess() in sequence, and
    // dense_traj_buffer already fully computed by this point, read-only from here on) -- never
    // `lidar_state`/`interval_stats`/etc again, so it's safe to run unlocked, concurrently with
    // align_and_update() still finishing a previous scan on another thread.
    const Sophus::SE3d scan_state_pose = scan_state.pose;
    const auto relative_pose_at_time = [scan_state_pose, this](const Nsec time) -> Sophus::SE3d {
        return scan_state_pose.inverse() * interpolate(dense_traj_buffer, to_seconds(time));
    };

#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    const auto clip_start_time = std::chrono::steady_clock::now();
#endif
    // Task 41: clip the raw scan first (glim's order), then run the base pass on the still-undeskewed clipped
    // points; DecoupledScanIndexer's timestamp-carrying overload deskews each preprocess voxel's representative
    // right after the base pass builds it, before the ICP regroup runs (Task 91: the only preprocessing path).
    auto [clipped_points, clipped_timestamps] = clip_scan(scan, timestamps, config);
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    const double clip_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - clip_start_time).count();
    const auto decoupled_start_time = std::chrono::steady_clock::now();
#endif
    DecoupledPreprocessResult decoupled_result;
    if (config.deskew) {
        const Sophus::SE3d scan_to_scan_motion_inverse = relative_pose_at_time(current_lidar_time).inverse();
        decoupled_result = m_decoupled_indexer.compute(
            clipped_points, clipped_timestamps, config.preprocess_voxel_size, config.icp_voxel_multiplier,
            [&](const Nsec t) -> Sophus::SE3d { return scan_to_scan_motion_inverse * relative_pose_at_time(t); },
            REDUCE_STRATEGY);
    } else {
        decoupled_result = m_decoupled_indexer.compute(clipped_points, config.preprocess_voxel_size,
                                                       config.icp_voxel_multiplier, REDUCE_STRATEGY);
    }
    Vector3dVector keypoints = std::move(decoupled_result.keypoints);
    std::vector<double> keypoint_times;
    if (config.pose_cov) {
        keypoint_times.reserve(keypoints.size());
        for (const uint32_t index : decoupled_result.keypoint_source_indices) {
            keypoint_times.push_back(to_seconds(clipped_timestamps[index] - current_lidar_time));
        }
    }
    // The map input is DecoupledScanIndexer's own (denser) base-pass output.
    Vector3dVector filtered_frame = std::move(decoupled_result.fine_points);
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    const double decoupled_preprocess_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - decoupled_start_time).count();
#endif

    if (keypoints.size() < 10) {
        const std::string error_msg =
            "Keypoints for ICP registration = " + std::to_string(keypoints.size()) +
            ", this is too little for ICP and likely unintended. Input scan size = " + std::to_string(scan.size()) +
            ". Config voxel size = " + std::to_string(effective_voxel_size(config)) +
            ". Either the input scan is corrupt (empty) or the downsampling is too aggressive.";
        throw std::invalid_argument(error_msg);
    }

    PreprocessedFrame pre;
    pre.current_lidar_time = current_lidar_time;
    pre.initial_guess = initial_guess;
    pre.filtered_frame = std::move(filtered_frame);
    pre.keypoints = std::move(keypoints);
    pre.keypoint_times = std::move(keypoint_times);
    pre.imu_statistics = imu_statistics;
    pre.velocity_end_offset = velocity_end_offset;
    pre.velocity_prediction = velocity_prediction;
    pre.has_velocity_prediction = has_velocity_prediction;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    // The deskew and the downsampling happen inside DecoupledScanIndexer::compute(): deskew_time_ms,
    // downsample_time_ms and map_deskew_time_ms stay 0.0, as on this path before Task 91.
    pre.preprocess_time_ms = clip_time_ms;
    pre.clip_time_ms = clip_time_ms;
    pre.decoupled_preprocess_time_ms = decoupled_preprocess_time_ms;
    pre.decoupled_timing = decoupled_result.timing;
#endif
    {
        // Task 95: the next preprocess() waits until align_and_update() of this frame commits its state.
        std::lock_guard<std::mutex> lock(_state_mutex);
        m_frame_in_flight = true;
    }
    return pre;
    }

    template <cio_lio::map::VoxelCellType CellType>
    void BasicLIO<CellType>::releaseFrame() {
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        m_frame_in_flight = false;
    }
    m_commit_condition.notify_all();
    }

    template <cio_lio::map::VoxelCellType CellType>
    Vector3dVector BasicLIO<CellType>::align_and_update(const PreprocessedFrame& pre) {
    if (pre.bootstrap) {
        // bootstrap_first_scan() already did everything (state stamped, map seeded) inside preprocess().
        return pre.filtered_frame;
    }

    // Task 95: if this scan leaves before its commit (an exception in the ICP or the pose covariance), the frame is
    // released all the same, so that the next preprocess() does not wait for it forever.
    struct CommitGuard {
        BasicLIO& lio;
        bool committed{false};
        ~CommitGuard() {
            if (!committed) {
                lio.releaseFrame();
            }
        }
    } commit_guard{*this};

    bool accept_icp_update = true;
    Sophus::SE3d candidate_pose = pre.initial_guess;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    ICPDebugInfo debug_info;
    debug_info.initial_guess = pre.initial_guess;
    debug_info.lidar_time = pre.current_lidar_time;
    debug_info.optimized_pose = pre.initial_guess;
    debug_info.accepted_pose = pre.initial_guess;
    debug_info.accepted = false;
    debug_info.delta_norm = 0.0;
    debug_info.preprocess_time_ms = pre.preprocess_time_ms;
    debug_info.clip_time_ms = pre.clip_time_ms;
    debug_info.deskew_time_ms = pre.deskew_time_ms;
    debug_info.downsample_time_ms = pre.downsample_time_ms;
    debug_info.decoupled_preprocess_time_ms = pre.decoupled_preprocess_time_ms;
    debug_info.map_deskew_time_ms = pre.map_deskew_time_ms;
    debug_info.decoupled_timing = pre.decoupled_timing;
    debug_info.keypoints_count = static_cast<double>(pre.keypoints.size());
    debug_info.filtered_frame_count = static_cast<double>(pre.filtered_frame.size());
#endif
    const bool map_is_empty = map.empty();
    if (!map_is_empty) {
        SCOPED_PROFILER("ICP");
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
        const auto icp_start_time = std::chrono::steady_clock::now();
#endif
        int icp_iterations = 0;
        // Task 73 (I3): with pose_cov the ICP keeps its last associations for the pose covariance.
        const Sophus::SE3d optimized_pose = m_arena.execute([&] {
            return icp(pre.keypoints, map, pre.initial_guess, config, icp_iterations,
                       config.pose_cov ? &m_icp_cells : nullptr);
        });
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
        debug_info.icp_time_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - icp_start_time).count();
        debug_info.icp_iterations = icp_iterations;
#endif

        const Sophus::SE3d motion = pre.initial_guess.inverse() * optimized_pose;
        const double delta_norm = motion.translation().norm();
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
        debug_info.optimized_pose = optimized_pose;
        debug_info.delta_norm = delta_norm;
#endif
        if (delta_norm > config.max_pose_delta) {
            std::cerr << "[WARNING] Rejecting ICP update: translation delta " << delta_norm
                      << " exceeds max_pose_delta=" << config.max_pose_delta << "\n";
            accept_icp_update = false;
            candidate_pose = pre.initial_guess;
        } else {
            accept_icp_update = true;
            candidate_pose = optimized_pose;
        }
    } else {
        accept_icp_update = false;
    }

    // Task 65: pose covariance at the accepted pose, against the map before it receives this scan.
    PoseCovarianceTerms pose_cov_terms;
    if constexpr (std::is_same_v<CellType, CovarianceInformedCell>) {
    if (config.pose_cov && !map_is_empty && accept_icp_update) {
        // L0 registration + L1 IMU of the deskew, reusing the ICP's last associations (I3, Task 73).
        const PoseCovarianceConfig pose_cov_config{
            .sigma = config.pose_cov_sigma,
            .variance_cap = POSE_COV_CAP,
            .max_correspondence_distance = effective_scan_voxel_size(config),
            .deskew_imu = true,
            .deskew_noise = DeskewNoise{.gyro_noise_density = config.imu_gyro_noise_density,
                                        .acc_noise_density = config.imu_acc_noise_density,
                                        .gyro_bias_sigma = config.imu_gyro_bias_sigma,
                                        .velocity_sigma = POSE_COV_VELOCITY_SIGMA,
                                        .time_offset_sigma = config.pose_cov_dt_sigma},
            .diagnostics = pose_cov_diagnostics};
        pose_cov_terms = m_arena.execute([&] {
            return computePoseCovariance(pre.keypoints, pre.keypoint_times, pre.imu_statistics, map, candidate_pose,
                                         pose_cov_config, &m_icp_cells);
        });
    }
    }

    {
        // Task 34: guards the lidar_state/imu_state/poses_with_timestamps commit -- the same state
        // preprocess() reads (under this same mutex) for a later scan, possibly concurrently on another
        // thread. Released before map.update() below, which only this phase ever touches (see
        // BaseNode::local_map_mutex for its own synchronization against the map-publish thread).
        std::lock_guard<std::mutex> lock(_state_mutex);

        const double dt = to_seconds(pre.current_lidar_time - lidar_state.time);
        const Eigen::Vector3d previous_velocity = lidar_state.velocity;
        const Sophus::SE3d motion_from_prev = lidar_state.pose.inverse() * candidate_pose;
        Eigen::Vector6d local_velocity = Eigen::Vector6d::Zero();
        Eigen::Vector3d local_linear_acceleration = Eigen::Vector3d::Zero();
        const bool valid_velocity_dt = dt > EPSILON && (config.min_lidar_dt <= 0.0 || dt >= config.min_lidar_dt);
        if (valid_velocity_dt) {
            local_velocity = motion_from_prev.log() / dt;
            // Task 83: end-of-interval velocity, and the acceleration between two end-of-interval velocities.
            local_velocity.head<3>() += pre.velocity_end_offset;
            if (config.velocity_filter_gain < 1.0 && pre.has_velocity_prediction) {
                // Task 87: the registration carries K of the velocity, the IMU prediction 1 - K.
                const double gain = std::clamp(config.velocity_filter_gain, 0.0, 1.0);
                local_velocity.head<3>() =
                    pre.velocity_prediction + gain * (local_velocity.head<3>() - pre.velocity_prediction);
            }
            local_linear_acceleration =
                (local_velocity.head<3>() - motion_from_prev.so3().inverse() * previous_velocity) / dt;
        } else {
            local_velocity.head<3>() = motion_from_prev.so3().inverse() * previous_velocity;
        }
        lidar_state.pose = candidate_pose;
        lidar_state.velocity = local_velocity.head<3>();
        lidar_state.angular_velocity = local_velocity.tail<3>();
        lidar_state.linear_acceleration = local_linear_acceleration;
        if (config.pose_cov) {
            lidar_state.pose_covariance = pose_cov_terms.valid
                                              ? pose_cov_terms.total
                                              : Eigen::Matrix6d(POSE_COV_CAP * Eigen::Matrix6d::Identity());
            // Task 72 (L5): drift over the last D scans, from every scan's covariance.
            const auto window_start = std::chrono::steady_clock::now();
            m_drift_short.add(candidate_pose, lidar_state.pose_covariance);
            m_drift_long.add(candidate_pose, lidar_state.pose_covariance);
            pose_cov_terms.drift_short = m_drift_short.covariance();
            pose_cov_terms.drift_long = m_drift_long.covariance();
            pose_cov_terms.drift_short_scans = m_drift_short.size();
            pose_cov_terms.drift_long_scans = m_drift_long.size();
            if (pose_cov_diagnostics) {
                pose_cov_terms.window_time_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - window_start).count();
            }
            last_pose_cov = pose_cov_terms;
        }

        // even if map is empty, time should still update
        lidar_state.time = pre.current_lidar_time;
        // reset imu to last know lidar state
        imu_state = lidar_state;

        poses_with_timestamps.emplace_back(lidar_state.time, lidar_state.pose);
        // Task 95: the state of this scan is committed; the next preprocess() may start from it.
        m_frame_in_flight = false;
        commit_guard.committed = true;
    }
    m_commit_condition.notify_all();

    // Task 80: the oracle map's pose for this scan, if any; cleared even when the map is not updated.
    const Sophus::SE3d map_pose = map_pose_override.value_or(lidar_state.pose);
    map_pose_override.reset();
    // Task 83: with the viewpoint gate a registered scan enters the map only from a new viewpoint.
    last_scan_mapped = map_is_empty || (accept_icp_update && newViewpoint(map_pose));
    if (last_scan_mapped) {
        m_last_map_pose = map_pose;
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
        const auto map_update_start_time = std::chrono::steady_clock::now();
#endif
        // Task 44: the map receives the dense base pass (fine_points, via pre.filtered_frame).
        m_arena.execute([&] { map.update(pre.filtered_frame, map_pose); });
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
        debug_info.map_update_time_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - map_update_start_time).count();
        debug_info.map_timing = map.lastUpdateTiming();
        debug_info.map_cell_count = static_cast<double>(map.cellCount());
#endif
    }
#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
    debug_info.accepted = accept_icp_update;
    debug_info.accepted_pose = lidar_state.pose;
    last_debug_info = debug_info;
#endif

    return pre.filtered_frame;
    }

    template <cio_lio::map::VoxelCellType CellType>
    bool BasicLIO<CellType>::newViewpoint(const Sophus::SE3d& map_pose) const {
    const bool gated = config.map_update_min_translation > 0.0 || config.map_update_min_rotation > 0.0;
    if (!gated || !m_last_map_pose.has_value()) {
        return true;
    }
    const Sophus::SE3d step = m_last_map_pose->inverse() * map_pose;
    const bool moved = config.map_update_min_translation > 0.0 &&
                       step.translation().norm() >= config.map_update_min_translation;
    const bool turned = config.map_update_min_rotation > 0.0 &&
                        step.so3().log().norm() >= config.map_update_min_rotation * std::numbers::pi / 180.0;
    return moved || turned;
    }

    template <cio_lio::map::VoxelCellType CellType>
    Vector3dVector BasicLIO<CellType>::register_scan(const Vector3dVector& scan, const TimestampVector& timestamps) {
    return align_and_update(preprocess(scan, timestamps));
    }

    template <cio_lio::map::VoxelCellType CellType>
    Vector3dVector BasicLIO<CellType>::register_scan(const Sophus::SE3d& extrinsic_lidar2base,
                                    const Vector3dVector& scan,
                                    const TimestampVector& timestamps) {
    if (extrinsic_lidar2base.log().norm() < EPSILON) {
        return register_scan(scan, timestamps);
    }

    Vector3dVector transformed_scan(scan.size());
    std::transform(scan.cbegin(), scan.cend(), transformed_scan.begin(),
                    [&](const Eigen::Vector3d& p) { return extrinsic_lidar2base * p; });
    Vector3dVector frame = register_scan(transformed_scan, timestamps);
    transform_points(extrinsic_lidar2base.inverse(), frame);
    return frame;
    }

    double effective_voxel_size(const LIOConfig& config) {
        return config.voxel_size;
    }

    double effective_scan_voxel_size(const LIOConfig& config) {
        return config.preprocess_voxel_size * static_cast<double>(config.icp_voxel_multiplier);
    }

    // Task 93: the cell types the odometry is built for (a new cell type is one more line here).
    template class BasicLIO<CovarianceInformedCell>;
};