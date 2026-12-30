// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks domain::attachment's quantities: each truth-sensed quantity's name
// is its field's .arow name, and each gives the value type its kinds read.
// Compile-time only.
#include <string_view>
#include <type_traits>

#include "domain/attachment/sim_quantities.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/transform.hpp"

namespace quantity = achilles::domain::attachment::quantity;
using achilles::domain::math::Scalar;
using achilles::domain::math::Vector3;
using achilles::domain::spatial::SpatialVelocity;
using achilles::domain::spatial::Transform;

static_assert(
    quantity::JointPosition::kName == std::string_view("joint_position")
);
static_assert(
    quantity::WorldTransform::kName == std::string_view("world_transform")
);
static_assert(std::is_same_v<quantity::JointPosition::Value, Transform<float>>);
static_assert(std::is_same_v<
              quantity::JointVelocity::Value,
              SpatialVelocity<float>>);
static_assert(std::is_same_v<quantity::CollisionRadius::Value, Scalar<float>>);
static_assert(std::is_same_v<quantity::VisualExtents::Value, Vector3<float>>);
