// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers algorithms/sim_types.hpp: the sim's scalar and lane width, and the
// assemblers every field is stored through, each round-tripping its value.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>
#include <xsimd/xsimd.hpp>

#include "algorithms/sim_types.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/transform.hpp"
#include "policy/layout/planar_layout.hpp"

using achilles::algorithms::kCollisionGroupCount;
using achilles::algorithms::kLanes;
using achilles::algorithms::kSweptBoxContactSlots;
using achilles::algorithms::MathematicalT;
using achilles::algorithms::TransformAssembler;
using achilles::algorithms::Vector3Assembler;
using achilles::policy::layout::PlanarLayout;

// One lane per float of the batch, and every contact bit of a lane group
// fits one int32 word.
static_assert(kLanes == MathematicalT::size);
static_assert(kLanes * kSweptBoxContactSlots <= 32);
static_assert(kCollisionGroupCount == 16);

// A Vector3 and a Transform round-trip through their assemblers at the sim's
// scalar: what every field's Load and Store rely on.
TEST(SimTypesAssemblers, RoundTripTheirValues) {
  alignas(64) std::array<float, 7> leaves{};
  auto* field0 = std::bit_cast<std::byte*>(leaves.data());
  using V = Vector3Assembler<float>;
  V::Write<float, PlanarLayout>(
      field0, sizeof(float), achilles::domain::math::Vector3<float>(1, 2, 3)
  );
  EXPECT_FLOAT_EQ(
      (V::Read<float, PlanarLayout>(field0, sizeof(float)).Y()), 2.0F
  );
  using T = TransformAssembler<float>;
  const achilles::domain::spatial::Transform<float> pose(1, 2, 3, 1, 0, 0, 0);
  T::Write<float, PlanarLayout>(field0, sizeof(float), pose);
  const auto read = T::Read<float, PlanarLayout>(field0, sizeof(float));
  EXPECT_FLOAT_EQ(read.Translation().Z(), 3.0F);
  EXPECT_FLOAT_EQ(read.Rotation().W(), 1.0F);
}
