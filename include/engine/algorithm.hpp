// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// An algorithm: a field enum and its traits, and the view they resolve to.

#pragma once

#include <concepts>
#include <cstddef>

#include "engine/spec/field_binding.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/step_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view.hpp"
#include "engine/view/view_factory.hpp"

namespace achilles::engine {

// Ties one field enum to its Traits and the View built from them: everything
// SimAllocator needs to host it. Hosting is all an Algorithm is for; what runs
// each tick is a list of Steps, named separately. EnumT and TraitsT are
// recovered by partial specialization (AlgorithmBuilder), since a template
// can't be handed back out of an alias.
// Example: using ABAAlgorithm = engine::Algorithm<ABAField, ABAFieldTraits>;
template <spec::FieldEnumLike EnumT, template <EnumT> class TraitsT>
struct Algorithm {
  using Enum = EnumT;                              // its fields
  using View = view::ViewFactory<EnumT, TraitsT>;  // its typed access
};

// Guarantees AlgorithmT is hostable: a well-formed field enum, and a View over
// it that's ViewLike.
template <typename AlgorithmT>
concept AlgorithmLike = requires {
  typename AlgorithmT::Enum;
  typename AlgorithmT::View;
  requires spec::FieldEnumLike<typename AlgorithmT::Enum>;
  requires spec::ViewLike<typename AlgorithmT::View, typename AlgorithmT::Enum>;
};

}  // namespace achilles::engine
