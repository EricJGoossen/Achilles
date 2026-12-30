// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Builds a view type from an algorithm's traits.

#pragma once

#include <cstddef>
#include <utility>

#include "engine/binding.hpp"
#include "engine/spec/field_binding.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/view/view.hpp"

namespace achilles::engine::view {

// Declared, never defined: names the View whose field i binds Traits<i>'s
// Layout, Assembler, Indexing, Buffering and Ordering, each defaulted as
// binding.hpp says. The one place a field's Traits becomes what View stores,
// so rebinding a field is a one-line change to its Traits.
//
// EnumT: the field enum.
// Traits: its field traits.
// Is: every field's index.
// Returns: the View type, inside decltype only.
// Example: decltype(MakeViewFromTraits<E, T>(Indices{}))
template <typename EnumT, template <EnumT> class Traits, size_t... Is>
auto MakeViewFromTraits(std::index_sequence<Is...>)
    -> View<
        EnumT,
        spec::FieldBinding<
            engine::FieldLayoutT<EnumT, Traits, static_cast<EnumT>(Is)>,
            typename Traits<static_cast<EnumT>(Is)>::Assembler,
            engine::FieldIndexingT<EnumT, Traits, static_cast<EnumT>(Is)>,
            engine::FieldBufferingT<EnumT, Traits, static_cast<EnumT>(Is)>,
            engine::FieldOrderingT<EnumT, Traits, static_cast<EnumT>(Is)>>...>;

// The View an algorithm's fields make: one binding per field, from its Traits.
// Example: using ABAView = engine::view::ViewFactory<ABAField, ABAFieldTraits>;
template <typename EnumT, template <EnumT> class Traits>
  requires spec::FieldTraitsLike<EnumT, Traits>
using ViewFactory = decltype(MakeViewFromTraits<EnumT, Traits>(
    std::make_index_sequence<static_cast<size_t>(EnumT::kCount)>{}
));

}  // namespace achilles::engine::view
