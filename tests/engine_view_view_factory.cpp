// Tests for include/engine/view/view_factory.hpp.
#include <gtest/gtest.h>

#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/vector3.hpp"
#include "engine/spec/field_binding.hpp"
#include "engine/view/view.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "support/toy_field.hpp"

using achilles::algorithms::Vector3Assembler;
using achilles::engine::spec::FieldBinding;
using achilles::engine::view::View;
using achilles::engine::view::ViewFactory;
using achilles::policy::layout::PlanarLayout;
using achilles::test_support::ToyField;
using achilles::test_support::ToyFieldTraits;
using achilles::test_support::ToyView;

// ViewFactory is pure compile-time type computation (MakeViewFromTraits
// is declared, never defined -- it only exists to be named inside
// decltype()) -- there's no runtime behavior, so this is entirely
// static_asserts with an empty TEST body per file, same as
// engine_spec_field_contract.cpp/engine_spec_view_contract.cpp.

namespace {

// ViewFactory<ToyField, ToyFieldTraits> must be exactly
// View<ToyField, FieldBinding<PlanarLayout, Vector3Assembler<float>>,
// FieldBinding<PlanarLayout, Vector3Assembler<float>>> -- the concrete type
// support/toy_field.hpp's own ToyView alias already names, checked here as
// an independent assertion rather than trusting that alias's definition.
static_assert(std::is_same_v<
              ViewFactory<ToyField, ToyFieldTraits>,
              View<
                  ToyField,
                  FieldBinding<PlanarLayout, Vector3Assembler<float>>,
                  FieldBinding<PlanarLayout, Vector3Assembler<float>>>>);
static_assert(std::is_same_v<ViewFactory<ToyField, ToyFieldTraits>, ToyView>);

// Same check against the real, already-shipping ABA case: ViewFactory's
// output must be exactly ABAView (algorithms/aba/aba_data.hpp).
static_assert(std::is_same_v<
              ViewFactory<
                  achilles::algorithms::aba::ABAField,
                  achilles::algorithms::aba::ABAFieldTraits>,
              achilles::algorithms::aba::ABAView>);

}  // namespace

TEST(ViewFactory, ProducesTheExactExpectedViewType) { SUCCEED(); }
