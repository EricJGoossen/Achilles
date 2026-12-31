// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The whole sim's config, as loaded from sim_config.yaml: every algorithm's
// own config together.

#pragma once

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/contact_solver/contact_solver_data.hpp"

namespace achilles::interface {

// The whole sim's config. Each Algorithm that reads config declares its own,
// and this derives from all of them, so a Step takes the base it declared
// (const ABAConfig&) without naming this type.
// Example: SimConfig config = LoadSimConfig("config.yaml");
struct SimConfig : algorithms::aba::ABAConfig,
                   algorithms::contact_solver::ContactSolverConfig {
  // A default-constructed SimConfig, named so LoadSimConfig has an explicit
  // fallback.
  //
  // Returns: the defaults.
  // Example: SimConfig config = SimConfig::Default();
  static SimConfig Default() { return SimConfig{}; }
};

}  // namespace achilles::interface
