// The whole sim's config, as loaded from sim_config.yaml: every algorithm's
// own config together.

#pragma once

#include "algorithms/aba/aba_data.hpp"

namespace achilles::interface {

// Each algorithm that reads config declares its own, and the sim's config
// derives from all of them, so a step takes its own config by reference to the
// base it declared (const ABAConfig&) without naming this type.
struct SimConfig : algorithms::aba::ABAConfig {
  // Same values as a default-constructed SimConfig -- named, the same way
  // Transform::Identity()/Velocity::Zero() are, so LoadSimConfig has an
  // explicit thing to fall back to rather than relying on an implicit {}.
  static SimConfig Default() { return SimConfig{}; }
};

}  // namespace achilles::interface
