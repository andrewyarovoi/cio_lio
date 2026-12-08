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

#include "cio_lio_map/cell_model_config.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include <span>
#include <tuple>
#include <vector>

namespace cio_lio::map {

    inline constexpr size_t kMaxPointsPerVoxel = 20;
    using Matrix3_6d = Eigen::Matrix<double, 3, 6>;
    using Matrix6d = Eigen::Matrix<double, 6, 6>;
    using Vector6d = Eigen::Matrix<double, 6, 1>;
    using LinearSystem = std::tuple<Matrix6d, Vector6d, double>;
    using visualizeInformation = std::tuple<Eigen::Vector3d, Eigen::Matrix3d, int>;
    using PointList = std::vector<Eigen::Vector3d>;

    // Thinnest direction of a cell's points: smallest eigenvalue of covariance() (clamped at 0) and its
    // eigenvector, the normal of a plane (pose covariance, TASK.md Task 65).
    struct CellNormal
    {
        double lambda0{0.0};
        Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
    };

    // Map A cell: weighted mean and scatter of the points it received, and a plane or gaussian model of them
    // (CellModelConfig). Points arrive one scan's group at a time. Task 93: the model parameters come with each call
    // (the map holds them), the cell keeps no global state.
    class CovarianceInformedCell
    {
        public:
            using ModelConfig = CellModelConfig;

            CovarianceInformedCell();

            // One scan's worth of points falling in this cell: each weighs min(1, 1/n), and the model is
            // re-selected once at the end.
            void addScanGroup(std::span<const Eigen::Vector3d> points, const CellModelConfig& config);
            // addScanGroup() without the model re-selection: the map runs the statistics of every cell first
            // and update_information() afterwards, so the two costs can be measured apart.
            void addScanGroupStatistics(std::span<const Eigen::Vector3d> points);
            void get_points(PointList& points) const;
            void get_information(visualizeInformation& info) const;
            void update_information(const CellModelConfig& config);
            // Body-frame point plus pose; right-perturbation Jacobian J = [R, -R*hat(point_local)].
            // Active or young cells (Task 97) only; a cell with no model contributes nothing.
            void get_contribution(const Eigen::Vector3d& point_local, const Sophus::SE3d& pose, LinearSystem& ls,
                                  const CellModelConfig& config) const;
            // Fast overload taking precomputed world point and rotation matrix to avoid per-point
            // quaternion rotation and matrix conversions on the ICP hot path.
            void get_contribution(const Eigen::Vector3d& point_local, const Eigen::Vector3d& point_world,
                                  const Eigen::Matrix3d& rotation, LinearSystem& ls,
                                  const CellModelConfig& config) const;
            double get_distance(const Eigen::Vector3d& point) const;
            double get_squared_distance(const Eigen::Vector3d& point) const { return (m_mean - point).squaredNorm(); }
            bool isActive() const;
            // Task 97: not active yet, but with a young model (CellModelConfig::young_model): an ICP correspondence
            // only when the map selection admits young cells (CellSelection::ACTIVE_OR_YOUNG).
            bool isYoungUsable() const;

            CellModel model() const { return m_model; }
            int scanCount() const { return m_scan_count; }
            double weightSum() const { return m_weight_sum; }
            const Eigen::Vector3d& mean() const { return m_mean; }
            Eigen::Matrix3d covariance() const;
            // ICP information Omega of the cell (world frame), floor included.
            const Eigen::Matrix3d& information() const { return m_information_matrix; }
            // ICP robust weight of a world-frame residual pose * point - mean (1 without the robust kernel).
            double icpWeight(const Eigen::Vector3d& residual, const CellModelConfig& config) const;
            // Smallest eigenvalue and eigenvector of covariance(). Planes read them from their information matrix;
            // gaussians decompose covariance() on every call (the Sylvester shortcut of the model selection skips
            // the decomposition for them, and the cell keeps no normal).
            CellNormal thinnestDirection(const CellModelConfig& config) const;

            static constexpr std::size_t maxPointsPerVoxel = cio_lio::map::kMaxPointsPerVoxel;
            // Task 97: points a young cell needs before it selects a model (its covariance needs a shape).
            static constexpr int YOUNG_CELL_MIN_POINTS = 3;
        private:
            void addGroupStatistics(std::span<const Eigen::Vector3d> points, double weight);
            void updateInformationModel(const CellModelConfig& config);
            // Plane or gaussian from the current statistics; writes m_information_matrix.
            CellModel selectModel(const CellModelConfig& config);
            static double robustWeight(double squared_mahalanobis, const CellModelConfig& config);

            int m_accumulated_points;
            double m_weight_sum;
            double m_weight_sq_sum;
            Eigen::Vector3d m_mean;
            Eigen::Matrix3d m_covariance_sum;
            Eigen::Matrix3d m_information_matrix;
            int m_scan_count;
            CellModel m_model;
            // Task 97: model of a cell still younger than map_min_scans (INACTIVE without young_model).
            CellModel m_young_model;
            bool m_dirty;
    };

}
