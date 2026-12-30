// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::assembly::LeafAssembler: a whole record (or one scalar) as
// a single leaf -- the assembler of the attachments' per-kind records and of
// a plain scalar field.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <xsimd/xsimd.hpp>

#include "engine/assembly/leaf_assembler.hpp"
#include "policy/layout/planar_layout.hpp"

using achilles::engine::assembly::LeafAssembler;
using achilles::policy::layout::PlanarLayout;

namespace {

// A record type, as an attachment's state is.
struct Record {
  std::int32_t count = 0;  // a member
  float value = 0.0F;      // another
};

using Scalar = LeafAssembler<float>;
using Records = LeafAssembler<Record, double>;
using Batch = xsimd::batch<float>;

}  // namespace

// A record round-trips whole through Write and Read, whichever of its
// record types it is: one leaf, no flattening.
TEST(LeafAssembler, ARecordRoundTripsWhole) {
  alignas(16) std::array<std::byte, sizeof(Record)> bytes{};
  Records::Write<Record, PlanarLayout>(bytes.data(), 0, Record{7, 2.5F});
  const Record read = Records::Read<Record, PlanarLayout>(bytes.data(), 0);
  EXPECT_EQ(read.count, 7);
  EXPECT_FLOAT_EQ(read.value, 2.5F);
  EXPECT_EQ(Records::kNumFields, 1U);
}

// A scalar loads as a scalar or a batch, broadcasts to every lane, and
// accumulates in place: what a reduction adds into.
TEST(LeafAssembler, AScalarLoadsBroadcastsAndAccumulates) {
  alignas(64) std::array<float, Batch::size> values{};
  auto* bytes = std::bit_cast<std::byte*>(values.data());
  Scalar::Write<float, PlanarLayout>(bytes, 0, 3.0F);
  EXPECT_FLOAT_EQ((Scalar::Read<float, PlanarLayout>(bytes, 0)), 3.0F);
  const Batch all = Scalar::Broadcast<Batch, PlanarLayout>(bytes, 0);
  EXPECT_FLOAT_EQ(all.get(Batch::size - 1), 3.0F);
  Scalar::Accumulate<float, PlanarLayout>(bytes, 0, 1.5F);
  EXPECT_FLOAT_EQ(values[0], 4.5F);
  EXPECT_FLOAT_EQ(Scalar::Zero<float>(), 0.0F);
}

// Padding rows seed with the first record type's default.
TEST(LeafAssembler, PadsWithADefaultRecord) {
  EXPECT_EQ(Records::PaddingSeed().count, 0);
  EXPECT_FLOAT_EQ(Scalar::PaddingSeed(), 0.0F);
}
