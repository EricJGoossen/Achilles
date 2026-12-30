// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers interface::SimConfig: the whole sim's config, a step's own config as
// its base, and its named defaults.
#include <gtest/gtest.h>

#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "interface/sim_config.hpp"

using achilles::algorithms::aba::ABAConfig;
using achilles::interface::SimConfig;

// A step taking its own config by reference to its base is handed the
// sim's: the derivation that lets ABA never name SimConfig.
static_assert(std::is_base_of_v<ABAConfig, SimConfig>);

// Default() is a default-constructed config: an unmoved base at the origin,
// with no gravity, what LoadSimConfig falls back to field by field.
TEST(SimConfig, DefaultIsADefaultConstructedConfig) {
  const SimConfig config = SimConfig::Default();
  const ABAConfig& base = config;
  EXPECT_FLOAT_EQ(base.world_base_transform.Translation().X().get(0), 0.0F);
  EXPECT_FLOAT_EQ(base.world_base_transform.Rotation().W().get(0), 1.0F);
  EXPECT_FLOAT_EQ(base.base_velocity.Angular().X().get(0), 0.0F);
  EXPECT_FLOAT_EQ(base.base_acceleration.Linear().Z().get(0), 0.0F);
}
