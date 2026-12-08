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

#include "bonxai/grid_coord.hpp"
#include "cio_lio_map/util.hpp"
#include <bonxai/bonxai.hpp>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <sophus/se3.hpp>
#include "cio_lio_map/voxel_cell.hpp"

#include <sys/types.h>
#include <array>
#include <cstdint>
#include <vector>
#include <utility>
#include <memory>
#include <thread>


namespace cio_lio::map
{
    using Voxel = Eigen::Vector3i;
    // Task 91: the ICP searches only the query point's own cell and the far cells are removed after every update
    // (the 27-neighbour search and the clip_every option were removed: no measured benefit, TASK.md Task 91).
    struct localMapConfiguration
    {
        double voxel_size;
        double clipping_distance;
    };
    // Wall-clock cost of the last BonxaiLocalMap::update(), by phase (TASK.md, Task 58). A handful of clock reads
    // per scan, so it is always collected.
    struct MapUpdateTiming
    {
        double transform_ms = 0.0;   // points to world frame
        double grouping_ms = 0.0;    // voxel keys, radix sort, gather into per-cell runs
        double cells_ms = 0.0;       // lookup or creation of one cell per group
        double statistics_ms = 0.0;  // per-cell mean/covariance accumulation
        double model_ms = 0.0;       // per-cell model selection and information matrix
        double clip_ms = 0.0;        // far-cell removal
        double release_ms = 0.0;     // periodic Bonxai memory release
        std::size_t points = 0;
        std::size_t groups = 0;      // cells touched by this update
        std::size_t created = 0;     // of which new: how much the update expanded the map (Task 78)
        // Touched cells by model after the update: [0] inactive, [1] plane, [2] gaussian (CellModel order).
        std::array<std::size_t, 3> models{};
    };

    template <VoxelCellType CellType>
    class BonxaiLocalMap
    {
        public:
            /** Task 37: caches the last-visited tree nodes (Bonxai's own ConstAccessor, see
             *  bonxai.hpp) to skip a full hash-map traversal when consecutive queries land in the
             *  same or a nearby node. Exposed so a caller doing many queries in a row (e.g. one TBB
             *  range's worth of ICP correspondence-search points) can create exactly one and reuse
             *  it, instead of paying a cold-cache traversal on every single query -- see
             *  get_closest_neighbor()'s two overloads below. */
            using ConstAccessor = typename Bonxai::VoxelGrid<CellType>::ConstAccessor;
            using CellConfig = typename CellType::ModelConfig;

            /** Task 93: the map holds the model parameters of its cells and passes them to every cell call, so each
             *  map (each LIO instance) has its own. */
            explicit BonxaiLocalMap(const localMapConfiguration& config, const CellConfig& cell_config = {});

            /** The model parameters of this map's cells (Task 93). */
            const CellConfig& cellConfig() const { return m_cell_config; }

            void clear();
            bool empty() const;
            /** Adds a scan (points in the sensor frame, pose to the map frame): the points are grouped by voxel
             *  and each touched cell receives its group with one CellType::addScanGroup(). */
            void update(const std::vector<Eigen::Vector3d>& points, const Sophus::SE3d& pose);
            void remove_points_far_from_location(const Eigen::Vector3d& origin);
            void pointcloud(std::vector<Eigen::Vector3d>& points) const;
            void covariance_information(std::vector<visualizeInformation>& covs_info) const;

            /** Task 37: caller-provided-accessor overload -- the one to use for repeated queries (e.g. a
             *  TBB range's worth of ICP correspondence-search points). Create one ConstAccessor per range
             *  (via create_const_accessor()) and pass it to every query in that range: never share one
             *  accessor across threads/ranges (its cache state is not thread-safe to share), but reusing
             *  it across many sequential queries from the *same* range is exactly what its cache is for.
             *
             *  Follow-up investigation (2026-08-23, user-requested): `point_local` is the query point in
             *  the CALLER's local (sensor/body) frame, BEFORE `pose` is applied -- not a pre-transformed
             *  world-frame point, as this took before. The spatial lookup (which voxel to search) still
             *  uses the world-frame point (`pose * point_local`, computed internally); only the point
             *  handed to CellType::get_contribution() for the Jacobian changed frame, so the cell can
             *  build a RIGHT (body-frame) perturbation Jacobian instead of the old numerically
             *  ill-conditioned LEFT (world-frame) one -- see CovarianceInformedCell::get_contribution()'s
             *  doc comment for the full derivation and root-cause.
             *  Task 73: a non-null `cell` receives the cell found (nullptr if none), so that the pose covariance can
             *  reuse the ICP's associations; the search and the system are the same either way.
             *  Task 97: `selection` says whether young cells are admitted too (CellSelection). */
            bool get_closest_neighbor(ConstAccessor& accessor, const Eigen::Vector3d& point_local,
                                       const Sophus::SE3d& pose, LinearSystem& ls, double& closest_distance,
                                       const CellType** cell = nullptr,
                                       CellSelection selection = CellSelection::ACTIVE) const;

            /** Fast overload taking precomputed rotation matrix and translation vector (avoids per-point
             *  pose.rotationMatrix() conversions on the ICP hot path). */
            bool get_closest_neighbor(ConstAccessor& accessor, const Eigen::Vector3d& point_local,
                                       const Eigen::Matrix3d& rotation, const Eigen::Vector3d& translation,
                                       LinearSystem& ls, double& closest_distance,
                                       const CellType** cell = nullptr,
                                       CellSelection selection = CellSelection::ACTIVE) const;

            /** The cell the ICP associates with a world-frame point: the active cell of its voxel (with
             *  CellSelection::ACTIVE_OR_YOUNG also a young one, Task 97), nullptr if none. closest_distance is the
             *  distance from that cell's mean (max double if none). get_closest_neighbor() is this plus the cell's
             *  contribution; the pose covariance (TASK.md Task 65) uses the cell itself. */
            const CellType* get_closest_cell(ConstAccessor& accessor, const Eigen::Vector3d& query,
                                             double& closest_distance,
                                             CellSelection selection = CellSelection::ACTIVE) const;

            /** Single-query convenience overload: creates one throwaway accessor internally. Fine for
             *  occasional/isolated queries (tests, one-off lookups); prefer the accessor-taking overload
             *  above for any loop over multiple queries. See the accessor-taking overload's doc comment
             *  for `point_local`/`pose`'s meaning. */
            bool get_closest_neighbor(const Eigen::Vector3d& point_local, const Sophus::SE3d& pose, LinearSystem& ls,
                                       double& closest_distance) const;

            /** Creates a new ConstAccessor for repeated queries -- see get_closest_neighbor()'s accessor
             *  overload. Cheap to create; the cost this avoids is repeated *cold* tree traversals, not the
             *  accessor object itself. */
            ConstAccessor create_const_accessor() const;

            void release_unused_memory();

            /** The voxel resolution (m) this map's internal Bonxai::VoxelGrid was constructed with. */
            double voxel_size() const { return voxelgrid_->voxelSize(); }

            /** Phase timing of the last update() (Task 58). */
            const MapUpdateTiming& lastUpdateTiming() const { return m_last_timing; }
            /** Cells currently in the map. */
            std::size_t cellCount() const { return voxelgrid_->activeCellsCount(); }
        private:
            void addPointsGrouped(const std::vector<Eigen::Vector3d>& points);
            CellConfig m_cell_config;
            double clipping_distance_;
            MapUpdateTiming m_last_timing;
            std::unique_ptr<Bonxai::VoxelGrid<CellType>> voxelgrid_;
            unsigned int updates_since_last_release_ = 0;
            static constexpr unsigned int kReleaseMemoryEveryNUpdates = 50;

            // Reusable scratch buffers for update() / addPointsGrouped() / remove_points_far_from_location()
            // so steady-state scans avoid repeated heap allocations.
            std::vector<Eigen::Vector3d> m_transformed_points;
            std::vector<Eigen::Vector3i> m_coords;
            std::vector<Eigen::Vector3d> m_sorted_points;
            std::vector<CellType*> m_cells;
            std::vector<Bonxai::CoordT> m_far_cells;
    };
}