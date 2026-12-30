// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::narrow_phase::NarrowPhaseStep: a candidate pair's
// contact -- its distance into the ground and its active bit -- and none for
// a pair the broad phase didn't keep.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>

#include "algorithms/aba/aba_step.hpp"
#include "algorithms/broad_phase/broad_phase_step.hpp"
#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "algorithms/narrow_phase/narrow_phase_step.hpp"
#include "algorithms/sim_types.hpp"
#include "interface/sim_config.hpp"
#include "support/ball_on_ground.hpp"
#include "support/registered_sim.hpp"
#include "support/temp_dir.hpp"
#include "util/tmp.hpp"

using achilles::algorithms::ScalarOperationT;
using achilles::algorithms::aba::ABAStep;
using achilles::algorithms::broad_phase::BroadPhaseStep;
using achilles::algorithms::narrow_phase::NarrowPhaseAlgorithm;
using achilles::algorithms::narrow_phase::NarrowPhaseField;
using achilles::algorithms::narrow_phase::NarrowPhaseStep;
using achilles::interface::SimConfig;
using achilles::test_support::MakeBallOnGround;
using achilles::test_support::RegisteredSim;
using achilles::test_support::TempDir;

namespace {

// The collision pipeline's first two stages, after ABA places the bodies.
void RunPipeline(RegisteredSim& sim) {
  sim.SimContext()
      .Step<achilles::util::TypeList<ABAStep, BroadPhaseStep, NarrowPhaseStep>>(
          0.004F, SimConfig{}
      );
}

// Every active (slot, lane) bit, over every lane group of pairs.
std::uint64_t ActiveBits(const RegisteredSim& sim) {
  auto view = sim.ViewFor<NarrowPhaseAlgorithm>();
  std::uint64_t bits = 0;
  const auto groups =
      view.NumBatches<NarrowPhaseField::kContactActive, std::int32_t>();
  for (std::size_t g = 0; g < groups; ++g) {
    bits |= static_cast<std::uint32_t>(
        view.Load<NarrowPhaseField::kContactActive, std::int32_t>(g).AsStorage()
    );
  }
  return bits;
}

}  // namespace

// A sphere of radius 0.1 centered 0.09 over the top face is 0.01 into it:
// one active contact, that deep.
TEST(NarrowPhaseStep, FindsTheContactAndItsDepth) {
  TempDir dir;
  RegisteredSim sim = MakeBallOnGround(dir, 0.09F);
  RunPipeline(sim);
  ASSERT_NE(ActiveBits(sim), 0U);
  // The one pair is row 0 of the pair ordering; slot 0 holds the contact.
  const auto distance =
      sim.ViewFor<NarrowPhaseAlgorithm>()
          .Load<NarrowPhaseField::kContactDistance, ScalarOperationT>(0);
  EXPECT_NEAR(distance(0, 0), -0.01F, 1e-4F);
}

// A ball a meter up has no contact at all.
TEST(NarrowPhaseStep, AFarPairHasNoContact) {
  TempDir dir;
  RegisteredSim sim = MakeBallOnGround(dir, 1.0F);
  RunPipeline(sim);
  EXPECT_EQ(ActiveBits(sim), 0U);
}
