// Tests for include/engine/spec/op_contract.hpp.
#include <gtest/gtest.h>

#include <array>

#include "domain/math/vector3.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "support/toy_field.hpp"

using achilles::domain::math::Vector3;
using achilles::engine::spec::ArgData;
using achilles::engine::spec::ArgIndex;
using achilles::engine::spec::OpFitsViewLike;
using achilles::engine::spec::OpLike;
using achilles::test_support::ToyField;
using achilles::test_support::ToyView;

// OpLike/OpFitsViewLike are compile-time-only (concepts and consteval
// helpers, no runtime component of their own) -- see
// engine_spec_field_contract.cpp for why these are TESTs with empty bodies
// rather than bare static_asserts.

namespace {

// Minimal type satisfying exactly what OpLike requires: kInputs/kOutputs
// arrays sized to match operator()'s declared arity, one array entry per
// parameter in declaration order. Also satisfies OpFitsViewLike against
// ToyView, since its parameter types are exactly what reading/writing
// those fields as their own ScalarType produces.
struct OpArchetype {
  using FieldEnum = ToyField;

  static constexpr std::array<ArgData<FieldEnum>, 1> kInputs = {
      ArgData<FieldEnum>{FieldEnum::kPosition, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData<FieldEnum>, 1> kOutputs = {
      ArgData<FieldEnum>{FieldEnum::kVelocity, ArgIndex::kTarget},
  };

  void operator()(const Vector3<float>& position, Vector3<float>* velocity_out)
      const {
    *velocity_out = position;
  }
};
static_assert(OpLike<OpArchetype>);
static_assert(OpFitsViewLike<OpArchetype, ToyView>);

// OpFitsViewLike pairs an Op with a View, and OpArchetype is the smallest Op
// whose parameters are exactly what ToyView reads its fields as.
using OpFitsViewArchetype = OpArchetype;

// Exactly what OpHasInit requires: Initialize, and the init arrays naming
// its parameters. No operator(), so it isn't an OpLike on its own.
struct OpHasInitArchetype {
  using FieldEnum = ToyField;

  static constexpr std::array<ArgData<FieldEnum>, 0> kInitInputs = {};
  static constexpr std::array<ArgData<FieldEnum>, 1> kInitOutputs = {
      ArgData<FieldEnum>{FieldEnum::kVelocity, ArgIndex::kTarget},
  };

  void Initialize(Vector3<float>* velocity_out) const {
    *velocity_out = Vector3<float>::Zero();
  }
};
static_assert(achilles::engine::spec::OpHasInit<OpHasInitArchetype>);
static_assert(!achilles::engine::spec::OpHasInit<OpArchetype>);
static_assert(!OpLike<OpHasInitArchetype>);

// Arity mismatch: operator() takes 2 parameters, but kOutputs is declared
// empty -- kInputs.size() + kOutputs.size() (1) != the real arity (2).
// OpLike's own nested requirement (util::kArityOfV<...> ==
// kInputs.size() + kOutputs.size()) must catch this without needing
// OpFitsViewLike at all.
struct WrongArityOp {
  using FieldEnum = ToyField;

  static constexpr std::array<ArgData<FieldEnum>, 1> kInputs = {
      ArgData<FieldEnum>{FieldEnum::kPosition, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData<FieldEnum>, 0> kOutputs = {};

  void operator()(const Vector3<float>& position, Vector3<float>* velocity_out)
      const {
    *velocity_out = position;
  }
};
static_assert(!OpLike<WrongArityOp>);

// Right arity and right shape (OpLike holds), but the input parameter's
// declared type doesn't match what reading kPosition as ScalarType
// produces from ToyView -- here, a plain float instead of a
// Vector3<float>. This is exactly the "field/parameter silently paired
// wrong" case OpFitsViewLike exists to catch (see the comment on it in
// op_contract.hpp): OpLike alone has no opinion on *which* type a
// parameter should be, only that the arity lines up.
struct WrongParamTypeOp {
  using FieldEnum = ToyField;

  static constexpr std::array<ArgData<FieldEnum>, 1> kInputs = {
      ArgData<FieldEnum>{FieldEnum::kPosition, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData<FieldEnum>, 1> kOutputs = {
      ArgData<FieldEnum>{FieldEnum::kVelocity, ArgIndex::kTarget},
  };

  void operator()(const float& not_a_vector3, Vector3<float>* velocity_out)
      const {
    *velocity_out = Vector3<float>(not_a_vector3, not_a_vector3, not_a_vector3);
  }
};
static_assert(OpLike<WrongParamTypeOp>);
static_assert(!OpFitsViewLike<WrongParamTypeOp, ToyView>);

// Output parameter must be a pointer, not a reference or a value --
// caught the same way (OpLike is arity-only, OpFitsViewLike checks the
// actual shape).
struct OutputNotAPointerOp {
  using FieldEnum = ToyField;

  static constexpr std::array<ArgData<FieldEnum>, 1> kInputs = {
      ArgData<FieldEnum>{FieldEnum::kPosition, ArgIndex::kTarget},
  };
  static constexpr std::array<ArgData<FieldEnum>, 1> kOutputs = {
      ArgData<FieldEnum>{FieldEnum::kVelocity, ArgIndex::kTarget},
  };

  void operator()(const Vector3<float>& position, Vector3<float>& velocity_out)
      const {
    velocity_out = position;
  }
};
static_assert(OpLike<OutputNotAPointerOp>);
static_assert(!OpFitsViewLike<OutputNotAPointerOp, ToyView>);

}  // namespace

TEST(OpLikeConcept, ChecksArityIndependentOfParameterTypes) { SUCCEED(); }
TEST(OpArgsMatchViewConcept, CatchesFieldParameterTypeMismatches) { SUCCEED(); }
