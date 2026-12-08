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

// TASK.md Task 91: the parameter table of LIO::Config and LIO::Config::validate().

#include "cio_lio_core/lio.hpp"
#include "cio_lio_core/lio_config_fields.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

using cio_lio::core::LIO;
using cio_lio::core::ParameterLevel;
using cio_lio::core::visitConfigFields;
using Catch::Matchers::ContainsSubstring;

namespace {
// The validate() message for a config, empty if it passes.
std::string validationError(const LIO::Config& config) {
  try {
    config.validate();
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  return {};
}
} // namespace

TEST_CASE("the table lists 38 distinct parameters, each with a description, whose defaults are in range",
          "[lio_config]") {
  std::set<std::string> names;
  std::set<ParameterLevel> levels;
  const LIO::Config defaults;
  visitConfigFields([&](const auto& field) {
    INFO(field.name);
    REQUIRE(names.insert(std::string(field.name)).second);
    REQUIRE_FALSE(field.description.empty());
    levels.insert(field.level);
    using Value = std::remove_cvref_t<decltype(defaults.*field.member)>;
    if constexpr (!std::is_same_v<Value, bool>) {
      REQUIRE(field.min <= field.max);
      REQUIRE(defaults.*field.member >= field.min);
      REQUIRE(defaults.*field.member <= field.max);
    }
  });
  REQUIRE(names.size() == 38);
  REQUIRE(levels.size() == 4);
  REQUIRE(validationError(defaults).empty());
}

TEST_CASE("the table points every name at its own member", "[lio_config]") {
  // Setting each field through the table to a distinct in-range value and reading them back by name catches two
  // entries sharing a member.
  LIO::Config config;
  int index = 0;
  visitConfigFields([&](const auto& field) {
    using Value = std::remove_cvref_t<decltype(config.*field.member)>;
    if constexpr (std::is_same_v<Value, bool>) {
      config.*field.member = !(config.*field.member);
    } else {
      config.*field.member = field.max;
    }
    ++index;
  });
  const LIO::Config defaults;
  visitConfigFields([&](const auto& field) {
    INFO(field.name);
    using Value = std::remove_cvref_t<decltype(config.*field.member)>;
    if constexpr (std::is_same_v<Value, bool>) {
      REQUIRE(config.*field.member == !(defaults.*field.member));
    } else {
      REQUIRE(config.*field.member == field.max);
    }
  });
  REQUIRE(index == 38);
}

TEST_CASE("validate() rejects a value outside its range, naming the parameter", "[lio_config]") {
  LIO::Config config;
  config.icp_voxel_multiplier = 0;
  REQUIRE_THAT(validationError(config), ContainsSubstring("icp_voxel_multiplier"));

  config = LIO::Config{};
  config.velocity_filter_gain = 1.5;
  REQUIRE_THAT(validationError(config), ContainsSubstring("velocity_filter_gain"));

  config = LIO::Config{};
  config.voxel_size = std::numeric_limits<double>::quiet_NaN();
  REQUIRE_THAT(validationError(config), ContainsSubstring("voxel_size"));

  config = LIO::Config{};
  config.max_num_threads = -1;
  REQUIRE_THAT(validationError(config), ContainsSubstring("max_num_threads"));
}

TEST_CASE("validate() rejects min_range >= max_range", "[lio_config]") {
  LIO::Config config;
  config.min_range = 10.0;
  config.max_range = 10.0;
  REQUIRE_THAT(validationError(config), ContainsSubstring("min_range"));
  config.max_range = 10.5;
  REQUIRE(validationError(config).empty());
}

TEST_CASE("the LIO constructor validates its configuration", "[lio_config]") {
  LIO::Config config;
  config.preprocess_voxel_size = 0.0;
  REQUIRE_THROWS_AS(LIO(config), std::invalid_argument);
}

TEST_CASE("removed options: accepted only with the value the odometry now always uses", "[lio_config]") {
  using cio_lio::core::findRemovedConfigField;
  using cio_lio::core::removedConfigFieldError;
  // No removed option shares a name with a field of the table.
  visitConfigFields([](const auto& field) { REQUIRE(findRemovedConfigField(field.name) == nullptr); });
  REQUIRE(findRemovedConfigField("not_an_option") == nullptr);

  const auto error = [](std::string_view name, std::string_view value, bool pose_cov) {
    const auto* removed = findRemovedConfigField(name);
    REQUIRE(removed != nullptr);
    return removedConfigFieldError(*removed, value, pose_cov);
  };
  // The fixed value, written in any of the forms a YAML or ROS produces.
  REQUIRE(error("use_decoupled_downsampling", "true", false).empty());
  REQUIRE(error("use_decoupled_downsampling", "True", false).empty());
  REQUIRE(error("max_iterations", "100", false).empty());
  REQUIRE(error("max_correspondence_distance_multiplier", "1", false).empty());
  REQUIRE(error("max_correspondence_distance_multiplier", "1.000000", false).empty());
  // Another value: an error naming the option.
  REQUIRE_THAT(error("use_decoupled_downsampling", "false", false), ContainsSubstring("use_decoupled_downsampling"));
  REQUIRE_FALSE(error("max_iterations", "50", false).empty());
  REQUIRE_FALSE(error("map_update_warmup_scans", "5", false).empty());
  REQUIRE_FALSE(error("single_cell_search", "maybe", false).empty());
  // Options that no longer mattered take any value.
  REQUIRE(error("max_points_per_voxel", "20", false).empty());
  REQUIRE(error("scan_voxel_size", "0.3", false).empty());
  // The pose covariance's level switches count only with pose_cov.
  REQUIRE(error("pose_cov_imu", "false", false).empty());
  REQUIRE_FALSE(error("pose_cov_imu", "false", true).empty());
  REQUIRE(error("pose_cov_imu", "true", true).empty());
}

TEST_CASE("the standard configuration (ros_default.yaml) is valid", "[lio_config]") {
  LIO::Config config;
  config.voxel_size = 0.5;
  config.convergence_criterion = 1e-4;
  config.max_num_threads = 2;
  config.initialization_phase = true;
  config.preprocess_voxel_size = 0.25;
  config.icp_voxel_multiplier = 4;
  config.quad_n_ratio = 20.0;
  config.map_update_min_translation = 0.2;
  config.map_update_min_rotation = 2.0;
  config.pose_cov = true;
  config.pose_cov_drift_trans = 1e-3;
  config.pose_cov_drift_pitch = 2.618e-5;
  REQUIRE(validationError(config).empty());
}
