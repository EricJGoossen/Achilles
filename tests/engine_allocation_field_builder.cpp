// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::allocation::detail::FieldBuilder: one field's sizes, its
// zeroed carve, and its block count, straight from its policies. The full
// carve, seed, fill and replicate is covered end to end through SimAllocator
// (engine_allocation_sim_allocator.cpp).
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <vector>

#include "engine/allocation/field_builder.hpp"
#include "engine/allocation/topology_builder.hpp"
#include "engine/memory/arena.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "support/toy_buffered_field.hpp"
#include "support/toy_field.hpp"
#include "util/tmp.hpp"

using achilles::engine::allocation::detail::BuildPlanMap;
using achilles::engine::allocation::detail::FieldBuilder;
using achilles::engine::memory::Arena;
using achilles::policy::ordering::LinearOrdering;
using achilles::test_support::MakeToyArchetype;
using achilles::test_support::ToyBufferedField;
using achilles::test_support::ToyBufferedFieldTraits;
using achilles::test_support::ToyField;
using achilles::test_support::ToyFieldTraits;

namespace {

using Position = FieldBuilder<ToyField, ToyFieldTraits, ToyField::kPosition>;
using Command = FieldBuilder<
    ToyBufferedField,
    ToyBufferedFieldTraits,
    ToyBufferedField::kCommand>;

}  // namespace

// A field's rows are its ordering's view count: five instances, padded to
// the lane width, plus the base row.
TEST(FieldBuilderRows, AreItsOrderingsViewCount) {
  const std::array archetypes = {MakeToyArchetype(5)};
  const auto plans =
      BuildPlanMap<achilles::util::TypeList<LinearOrdering>>::Build(
          archetypes, Position::LaneCount()
      );
  const std::size_t rows = Position::RowCountFor(plans);
  EXPECT_GE(rows, 6U);
  EXPECT_EQ(rows % Position::LaneCount(), 0U);
  EXPECT_TRUE(Position::SegmentsFor(plans).empty());
}

// A row-indexed planar field holds one element per row, three leaves deep;
// a double-buffered one allocates two copies of it.
TEST(FieldBuilderBytes, ScaleWithRowsAndCopies) {
  const std::vector<std::size_t> none;
  EXPECT_EQ(Position::Elements(16), 16U);
  EXPECT_EQ(
      Position::BlockBytes(16, none), std::size_t{3} * 16 * sizeof(float)
  );
  EXPECT_EQ(Position::RegionBytes(16, none), Position::BlockBytes(16, none));
  EXPECT_EQ(Command::RegionBytes(16, none), 2 * Command::BlockBytes(16, none));
}

// A zeroed carve is zero, and an empty one is null without touching the
// arena: the arena never hands out zero bytes.
TEST(FieldBuilderAllocate, ZeroesABlockAndSkipsAnEmptyOne) {
  Arena arena(256, 64);
  EXPECT_EQ(Position::AllocateZeroed(arena, 0, 64), nullptr);
  EXPECT_EQ(arena.Used(), 0U);
  std::byte* block = Position::AllocateZeroed(arena, 64, 64);
  ASSERT_NE(block, nullptr);
  for (std::size_t i = 0; i < 64; ++i) {
    EXPECT_EQ(block[i], std::byte{0});
  }
}
