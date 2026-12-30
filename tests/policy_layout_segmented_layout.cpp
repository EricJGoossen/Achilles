// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::layout::SegmentedLayout: rows placed segment by segment,
// each segment at its own record type's size and alignment -- the layout of
// the attachments' per-kind records.
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "policy/layout/segmented_layout.hpp"
#include "util/tmp.hpp"

using achilles::policy::layout::SegmentedLayout;

namespace {

// What SegmentedLayout reads of an assembler: its Records list, here two
// record types of different sizes and alignments.
struct TwoRecords {
  using Records = achilles::util::TypeList<std::uint8_t, double>;
};

// Three one-byte rows, then two eight-byte rows.
const std::array<std::size_t, 3> kBoundaries = {0, 3, 5};

}  // namespace

// Each segment starts at its own record's alignment, after the one before:
// the bytes rows are at must suit the type stored there.
TEST(SegmentedLayoutSegments, PlacesEachSegmentAtItsRecordsAlignment) {
  const std::vector<std::size_t> table =
      SegmentedLayout::Segments<TwoRecords>(kBoundaries);
  // Begins, then byte offsets, then the block's size.
  EXPECT_EQ(table, (std::vector<std::size_t>{0, 3, 0, 8, 24}));
}

// A row's offset is its segment's start plus its place in the segment, and
// the cursor's element pointer agrees: the two ways a row is addressed.
TEST(SegmentedLayoutRowOffset, MatchesTheCursorsElement) {
  const auto table = SegmentedLayout::RowTableOf<TwoRecords>(
      SegmentedLayout::Segments<TwoRecords>(kBoundaries)
  );
  EXPECT_EQ((SegmentedLayout::RowOffset<TwoRecords, double>(4, table)), 16U);
  EXPECT_EQ(
      (SegmentedLayout::RowOffset<TwoRecords, std::uint8_t>(2, table)), 2U
  );

  alignas(8) std::array<std::byte, 24> block{};
  const auto bases =
      SegmentedLayout::CursorTableOf<TwoRecords>(block.data(), table);
  EXPECT_EQ(
      (SegmentedLayout::CursorElement<TwoRecords, double>(
          block.data(), bases, 4
      )),
      block.data() + 16
  );
  EXPECT_EQ(
      (SegmentedLayout::CursorElement<TwoRecords, std::uint8_t>(
          block.data(), bases, 1
      )),
      block.data() + 1
  );
}

// The block is the table's last entry, the end rounded to the largest
// alignment; the layout is one lane wide with no planar stride.
TEST(SegmentedLayoutBlockBytes, IsTheTablesEnd) {
  const auto table = SegmentedLayout::RowTableOf<TwoRecords>(
      SegmentedLayout::Segments<TwoRecords>(kBoundaries)
  );
  EXPECT_EQ((SegmentedLayout::BlockBytes<TwoRecords>(5, table)), 24U);
  EXPECT_EQ((SegmentedLayout::LaneCount<TwoRecords>()), 1U);
  EXPECT_EQ((SegmentedLayout::Alignment<TwoRecords>()), alignof(double));
  EXPECT_EQ((SegmentedLayout::StrideBytes<TwoRecords>(5)), 0U);
}

// No rows at all still gives a well-formed, empty block (testing.md 9.2).
TEST(SegmentedLayoutSegments, EmptySegmentsTakeNoBytes) {
  const std::array<std::size_t, 3> empty = {0, 0, 0};
  EXPECT_EQ(
      SegmentedLayout::Segments<TwoRecords>(empty),
      (std::vector<std::size_t>{0, 0, 0, 0, 0})
  );
}

// An ordering with the wrong number of segments for the record types.
TEST(SegmentedLayoutSegments, DiesOnTheWrongSegmentCount) {
  const std::array<std::size_t, 2> one = {0, 3};
  EXPECT_DEATH(
      (void)SegmentedLayout::Segments<TwoRecords>(one), "one segment per"
  );
}
