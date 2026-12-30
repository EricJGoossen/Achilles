// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers policy::layout::PlanarLayout: structure-of-arrays placement, one
// leaf at a time, every leaf's row stride rounded to the field's alignment.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <xsimd/xsimd.hpp>

#include "algorithms/sim_types.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"

using achilles::algorithms::ActivationMaskAssembler;
using achilles::algorithms::Vector3Assembler;
using achilles::policy::layout::LayoutPolicyLike;
using achilles::policy::layout::PlanarLayout;

static_assert(LayoutPolicyLike<PlanarLayout>);

// Lanes are the batch width of the field's own scalar, not float's.
TEST(
    PlanarLayoutLaneCount, MatchesXsimdBatchSizeForTheAssemblersOwnScalarType
) {
  EXPECT_EQ(
      PlanarLayout::LaneCount<Vector3Assembler<float>>(),
      xsimd::batch<float>::size
  );
  EXPECT_EQ(
      PlanarLayout::LaneCount<ActivationMaskAssembler<8>>(),
      xsimd::batch<std::int32_t>::size
  );
}

// Each leaf is aligned for a batch load of its own scalar.
TEST(
    PlanarLayoutAlignment, MatchesAlignofXsimdBatchForTheAssemblersOwnScalarType
) {
  EXPECT_EQ(
      PlanarLayout::Alignment<Vector3Assembler<float>>(),
      alignof(xsimd::batch<float>)
  );
  EXPECT_EQ(
      PlanarLayout::Alignment<ActivationMaskAssembler<8>>(),
      alignof(xsimd::batch<std::int32_t>)
  );
}

// Consecutive elements of a leaf are one scalar apart.
TEST(PlanarLayoutElementStrideBytes, EqualsSizeofScalarType) {
  EXPECT_EQ(
      PlanarLayout::ElementStrideBytes<Vector3Assembler<float>>(), sizeof(float)
  );
  EXPECT_EQ(
      PlanarLayout::ElementStrideBytes<ActivationMaskAssembler<8>>(),
      sizeof(std::int32_t)
  );
}

// StrideBytes is the raw padded_instances*sizeof(ScalarType) byte count,
// rounded UP to Alignment<A>() -- pick a padded_instances that leaves a
// remainder under float's own alignment, to actually exercise the
// rounding rather than coincidentally landing on a multiple already.
TEST(PlanarLayoutStrideBytes, RoundsUpToAlignment) {
  std::size_t alignment = PlanarLayout::Alignment<Vector3Assembler<float>>();
  std::size_t padded_instances = alignment / sizeof(float) + 1;
  std::size_t raw_bytes = padded_instances * sizeof(float);
  std::size_t expected = (raw_bytes + alignment - 1) / alignment * alignment;

  EXPECT_EQ(
      PlanarLayout::StrideBytes<Vector3Assembler<float>>(padded_instances),
      expected
  );
  EXPECT_GT(
      expected, raw_bytes
  );  // otherwise this test isn't exercising rounding
}

// A leaf already aligned isn't padded further.
TEST(PlanarLayoutStrideBytes, ExactMultipleOfAlignmentIsUnchanged) {
  std::size_t alignment = PlanarLayout::Alignment<Vector3Assembler<float>>();
  std::size_t padded_instances = 2 * alignment / sizeof(float);
  std::size_t raw_bytes = padded_instances * sizeof(float);

  EXPECT_EQ(
      PlanarLayout::StrideBytes<Vector3Assembler<float>>(padded_instances),
      raw_bytes
  );
}

// BlockBytes multiplies StrideBytes by kNumFields -- Vector3Assembler<T>
// flattens to 3 leaves (x, y, z), so its block is 3 independent leaf-arrays
// back to back, not one array of Vector3-sized elements.
TEST(PlanarLayoutBlockBytes, MultipliesStrideBytesByNumFields) {
  std::size_t padded_instances =
      PlanarLayout::LaneCount<Vector3Assembler<float>>();
  std::size_t stride =
      PlanarLayout::StrideBytes<Vector3Assembler<float>>(padded_instances);

  EXPECT_EQ(
      PlanarLayout::BlockBytes<Vector3Assembler<float>>(padded_instances),
      stride * 3
  );
}

// ActivationMaskAssembler<8> flattens to a single leaf (RepeatTypes<1>),
// so its BlockBytes is exactly one leaf's StrideBytes, not multiplied.
TEST(PlanarLayoutBlockBytes, SingleLeafAssemblerBlockBytesEqualsStrideBytes) {
  std::size_t padded_instances =
      PlanarLayout::LaneCount<ActivationMaskAssembler<8>>();
  std::size_t stride =
      PlanarLayout::StrideBytes<ActivationMaskAssembler<8>>(padded_instances);

  EXPECT_EQ(
      PlanarLayout::BlockBytes<ActivationMaskAssembler<8>>(padded_instances),
      stride
  );
}

// Only whole lane groups count as lane multiples.
TEST(PlanarLayoutIsLaneMultiple, TrueForExactMultipleFalseOtherwise) {
  std::size_t lane = PlanarLayout::LaneCount<Vector3Assembler<float>>();

  EXPECT_TRUE(PlanarLayout::IsLaneMultiple<Vector3Assembler<float>>(lane));
  EXPECT_TRUE(PlanarLayout::IsLaneMultiple<Vector3Assembler<float>>(2 * lane));
  EXPECT_TRUE(PlanarLayout::IsLaneMultiple<Vector3Assembler<float>>(0));
  EXPECT_FALSE(PlanarLayout::IsLaneMultiple<Vector3Assembler<float>>(lane + 1));
}
