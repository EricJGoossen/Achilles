// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/attachment_kinds/attachment_bindings.hpp: each quantity
// binds to the field that holds it, and reading that field gives the
// quantity's own value. Compile-time only.
#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/attachment_kinds/attachment_bindings.hpp"
#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "domain/attachment/sim_quantities.hpp"

using achilles::algorithms::aba::ABAAlgorithm;
using achilles::algorithms::aba::ABAField;
using achilles::algorithms::attachment_kinds::BoundInputT;
using achilles::algorithms::attachment_kinds::InputValueT;
using achilles::algorithms::attachment_kinds::kIsOwnInput;
using achilles::algorithms::attachment_kinds::OwnInput;
using achilles::algorithms::attachment_kinds::SimInput;
using achilles::algorithms::broad_phase::BroadPhaseAlgorithm;
using achilles::algorithms::broad_phase::BroadPhaseField;
namespace quantity = achilles::domain::attachment::quantity;

// Joint state is ABA's; a body's collision shape the broad phase's; how it
// looks the attachments' own.
static_assert(std::is_same_v<
              BoundInputT<quantity::JointPosition>,
              SimInput<ABAAlgorithm, ABAField::kJointPosition>>);
static_assert(std::is_same_v<
              BoundInputT<quantity::CollisionRadius>,
              SimInput<
                  BroadPhaseAlgorithm,
                  BroadPhaseField::kCollisionRadius>>);
static_assert(std::is_same_v<
              BoundInputT<quantity::VisualColor>,
              OwnInput<quantity::VisualColor>>);
static_assert(kIsOwnInput<BoundInputT<quantity::VisualColor>>);
static_assert(!kIsOwnInput<BoundInputT<quantity::WorldTransform>>);

// A kind receives the quantity's value, read at its own scalar.
static_assert(std::is_same_v<
              InputValueT<quantity::WorldTransform>,
              quantity::WorldTransform::Value>);
static_assert(std::is_same_v<
              InputValueT<OwnInput<quantity::VisualShape>>,
              quantity::VisualShape::Value>);
