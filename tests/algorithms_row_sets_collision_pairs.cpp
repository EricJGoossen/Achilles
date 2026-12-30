// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms::row_sets::CollisionPairs: the pairs of bodies whose
// collision groups and masks let them meet, read by name from the scene.
#include <gtest/gtest.h>

#include <cstddef>
#include <string>

#include "algorithms/row_sets/collision_pairs.hpp"
#include "support/ball_on_ground.hpp"
#include "support/registered_sim.hpp"
#include "support/temp_dir.hpp"

using achilles::algorithms::row_sets::CollisionMaskFields;
using achilles::algorithms::row_sets::CollisionPairs;
using achilles::test_support::BallJoint;
using achilles::test_support::CollisionFields;
using achilles::test_support::MakeRegisteredSim;
using achilles::test_support::RegisteredSim;
using achilles::test_support::TempDir;
using achilles::test_support::WeldedJoint;

namespace {

// How many real pairs the ordering made.
std::size_t PairCount(const RegisteredSim& sim) {
  const auto pairs = sim.TopologyFor<CollisionPairs>();
  std::size_t count = 0;
  for (std::size_t row = 0; row < pairs.Size(); ++row) {
    count += pairs.Partner(row) != decltype(pairs)::kNoPartner ? 1 : 0;
  }
  return count;
}

}  // namespace

// The groups and masks are read under the broad phase's field names.
TEST(CollisionPairs, ReadsTheBroadPhasesFieldNames) {
  EXPECT_EQ(CollisionMaskFields::kGroup, "collision_group");
  EXPECT_EQ(CollisionMaskFields::kMask, "collision_mask");
}

// A ball and the ground that admit each other are one pair; with the ball's
// mask cleared, none.
TEST(CollisionPairs, PairsOnlyBodiesTheirGroupsAdmit) {
  TempDir dir;
  const std::string ground = WeldedJoint(
      "ground", "world", -0.1F, CollisionFields("[1, 0.1, 1]", 0.0F, 1, 2)
  );
  const std::string root =
      WeldedJoint("world", "", 0.0F, CollisionFields("[0, 0, 0]", 0.0F, 0, 0));
  EXPECT_EQ(
      PairCount(MakeRegisteredSim(dir, root + ground + BallJoint(0.5F))), 1U
  );
  EXPECT_EQ(
      PairCount(MakeRegisteredSim(
          dir, root + ground + BallJoint(0.5F, "ball", 0.0F, 2.0F, 2, 0)
      )),
      0U
  );
}
