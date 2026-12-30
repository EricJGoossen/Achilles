// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers engine::op_invoker::OpInitializer: running an op's Initialize at
// the base row, its outputs stored back into their fields -- and nothing at
// all for an op without one.
#include <gtest/gtest.h>

#include <array>
#include <type_traits>

#include "domain/math/vector3.hpp"
#include "engine/op_invoker/op_initializer.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "support/toy_field.hpp"

using achilles::engine::op_invoker::OpInitializer;
using achilles::engine::spec::ArgData;
using achilles::engine::spec::ArgIndex;
using achilles::engine::spec::OpHasInit;
using achilles::test_support::MakeToySim;
using achilles::test_support::ToyAlgorithm;
using achilles::test_support::ToyField;
using achilles::test_support::ToyView;
using Vector3 = achilles::domain::math::Vector3<float>;

namespace {

// Seeds kVelocity from kPosition, doubled.
struct SeedOp {
  using FieldEnum = ToyField;
  static constexpr std::array<ArgData<ToyField>, 1> kInitInputs = {
      ArgData<ToyField>{ToyField::kPosition, ArgIndex::kTarget}
  };
  static constexpr std::array<ArgData<ToyField>, 1> kInitOutputs = {
      ArgData<ToyField>{ToyField::kVelocity, ArgIndex::kTarget}
  };
  void Initialize(const Vector3& position, Vector3* velocity_out) const {
    *velocity_out = position * 2.0F;
  }
};
static_assert(OpHasInit<SeedOp>);

// No Initialize at all.
struct PlainOp {
  using FieldEnum = ToyField;
};

// Opens OpInitializer's protected interface.
template <typename Op>
struct Probe : OpInitializer<Op, ToyView> {
  Probe(ToyView& view, const Op& op) : OpInitializer<Op, ToyView>(view, op) {}
  using OpInitializer<Op, ToyView>::InitializeAt;
};

}  // namespace

// Initialize reads its inputs at the row and writes its outputs back there,
// and touches no other row.
TEST(OpInitializer, RunsInitializeAtTheRow) {
  auto sim = MakeToySim(4);
  ToyView view = sim.ViewFor<ToyAlgorithm>();
  view.Store<ToyField::kPosition, float>(2, Vector3(1.0F, 2.0F, 3.0F));
  const SeedOp op;
  Probe<SeedOp>(view, op).InitializeAt(2);
  const Vector3 seeded = view.Load<ToyField::kVelocity, float>(2);
  EXPECT_FLOAT_EQ(seeded.X(), 2.0F);
  EXPECT_FLOAT_EQ(seeded.Z(), 6.0F);
  EXPECT_FLOAT_EQ((view.Load<ToyField::kVelocity, float>(1).X()), 0.0F);
}

// An op without Initialize builds an initializer that holds nothing
// (testing.md 9.2: both specializations).
TEST(OpInitializer, AnOpWithoutInitializeHoldsNothing) {
  static_assert(!OpHasInit<PlainOp>);
  struct PlainProbe : OpInitializer<PlainOp, ToyView> {
    PlainProbe(ToyView& view, const PlainOp& op)
        : OpInitializer<PlainOp, ToyView>(view, op) {}
  };
  auto sim = MakeToySim(1);
  ToyView view = sim.ViewFor<ToyAlgorithm>();
  const PlainProbe probe(view, PlainOp{});
  EXPECT_TRUE((std::is_empty_v<OpInitializer<PlainOp, ToyView>>));
}
