// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::broad_phase::BroadPhaseStep: a ball's bound against the
// ground's, marked a candidate pair exactly when they overlap, after ABA
// placed both.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>

#include "algorithms/aba/aba_step.hpp"
#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/broad_phase/broad_phase_step.hpp"
#include "algorithms/sim_types.hpp"
#include "interface/sim_config.hpp"
#include "support/ball_on_ground.hpp"
#include "support/registered_sim.hpp"
#include "support/temp_dir.hpp"
#include "util/tmp.hpp"

using achilles::algorithms::ScalarOperationT;
using achilles::algorithms::aba::ABAStep;
using achilles::algorithms::broad_phase::BroadPhaseAlgorithm;
using achilles::algorithms::broad_phase::BroadPhaseField;
using achilles::algorithms::broad_phase::BroadPhaseStep;
using achilles::interface::SimConfig;
using achilles::test_support::MakeBallOnGround;
using achilles::test_support::RegisteredSim;
using achilles::test_support::TempDir;

namespace {

// Every candidate bit the broad phase set, over every lane group of pairs.
std::uint64_t CandidateBits(const RegisteredSim& sim) {
  auto view = sim.ViewFor<BroadPhaseAlgorithm>();
  std::uint64_t bits = 0;
  const auto groups =
      view.NumBatches<BroadPhaseField::kBoundsOverlap, std::int32_t>();
  for (std::size_t g = 0; g < groups; ++g) {
    bits |= static_cast<std::uint32_t>(
        view.Load<BroadPhaseField::kBoundsOverlap, std::int32_t>(g).AsStorage()
    );
  }
  return bits;
}

// ABA places the bodies; then the broad phase.
void RunPipeline(RegisteredSim& sim) {
  sim.SimContext().Step<achilles::util::TypeList<ABAStep, BroadPhaseStep>>(
      0.004F, SimConfig{}
  );
}

}  // namespace

// A ball resting into the ground is a candidate: the one pair the
// collision groups allow.
TEST(BroadPhaseStep, MarksAnOverlappingPairACandidate) {
  TempDir dir;
  RegisteredSim sim = MakeBallOnGround(dir, 0.09F);
  RunPipeline(sim);
  EXPECT_NE(CandidateBits(sim), 0U);
}

// A ball a meter up is no candidate: bounds apart, beyond the margin.
TEST(BroadPhaseStep, LeavesAFarPairUnmarked) {
  TempDir dir;
  RegisteredSim sim = MakeBallOnGround(dir, 1.0F);
  RunPipeline(sim);
  EXPECT_EQ(CandidateBits(sim), 0U);
}
