// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetypes for policy/layout/base_layout.hpp, checked against
// their concepts. Compile-time only.
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"

using achilles::policy::layout::LayoutPolicyLike;
using achilles::policy::layout::PlanarLayout;
using achilles::policy::layout::SegmentedLayoutLike;

namespace {

// Exactly what LayoutPolicyLike requires: an empty type.
struct LayoutPolicyArchetype {};
static_assert(LayoutPolicyLike<LayoutPolicyArchetype>);
static_assert(!LayoutPolicyLike<int>);

// Exactly what SegmentedLayoutLike requires: a layout saying it's segmented.
struct SegmentedLayoutArchetype {
  static constexpr bool kSegmented = true;
};
static_assert(SegmentedLayoutLike<SegmentedLayoutArchetype>);
static_assert(!SegmentedLayoutLike<PlanarLayout>);

}  // namespace
