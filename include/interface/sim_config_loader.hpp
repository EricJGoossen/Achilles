// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Loads `sim_config.yaml`.

#pragma once

#include <filesystem>

#include "interface/sim_config.hpp"

namespace achilles::interface {

// Loads SimConfig from a flat YAML file. Never throws: anything absent or
// unusable falls back to SimConfig::Default(), field by field, and anything
// given but unusable (an unreadable file, a malformed field) prints a warning
// naming it. Every key below, and within it, is optional:
//   world_base_transform: {translation: [x, y, z], rotation: [w, x, y, z]}
//   base_velocity: {angular: [x, y, z], linear: [x, y, z]}
//   base_acceleration: {angular: [x, y, z], linear: [x, y, z]}
//
// path: the YAML file.
// Returns: the config.
// Example: SimConfig config = LoadSimConfig("scenes/pendulum/config.yaml");
SimConfig LoadSimConfig(const std::filesystem::path& path);

}  // namespace achilles::interface
