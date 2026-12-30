// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::allocation::detail::ParityFor: the parity a field's View
// reads, by its buffering.
#include <gtest/gtest.h>

#include <tuple>

#include "engine/allocation/allocation_maps.hpp"
#include "engine/context/sim_context.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"

using achilles::engine::allocation::detail::ParityFor;
using achilles::engine::context::BufferParitySlot;
using achilles::policy::buffering::BufferParity;
using achilles::policy::buffering::BufferSide;
using achilles::policy::buffering::DoubleBuffering;
using achilles::policy::buffering::SingleBuffering;

namespace {

struct GroupA;
struct GroupB;

}  // namespace

// A single-buffered field reads no parity; a double-buffered one reads its
// own group's, never another group's (testing.md 9.2: both overloads).
TEST(ParityFor, IsNoneOrTheFieldsOwnGroups) {
  BufferParity a{0};
  BufferParity b{1};
  const std::tuple<BufferParitySlot<GroupA>, BufferParitySlot<GroupB>> parities{
      {&a}, {&b}
  };
  EXPECT_EQ(ParityFor<SingleBuffering>(parities), nullptr);
  EXPECT_EQ(
      (ParityFor<DoubleBuffering<GroupA, BufferSide::kRead>>(parities)), &a
  );
  EXPECT_EQ(
      (ParityFor<DoubleBuffering<GroupB, BufferSide::kWrite>>(parities)), &b
  );
}
