// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concrete types: scalar, batch, lane count, the domain types at those,
// every domain type's assembler, and the shape constants.

#pragma once

#include <cstddef>
#include <cstdint>
#include <xsimd/xsimd.hpp>

#include "domain/geometry/barrel.hpp"
#include "domain/geometry/box.hpp"
#include "domain/geometry/rectangle.hpp"
#include "domain/geometry/segment.hpp"
#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/math/vector6.hpp"
#include "domain/spatial/dual.hpp"
#include "domain/spatial/inertia.hpp"
#include "domain/spatial/transform.hpp"
#include "engine/assembly/assembler.hpp"
#include "util/simd_ops.hpp"

namespace achilles::algorithms {
namespace math = achilles::domain::math;
namespace spatial = achilles::domain::spatial;
namespace geometry = achilles::domain::geometry;

using BatchOperationT = xsimd::batch<float>;  // one SIMD register of floats
using ScalarOperationT = float;               // one lane's scalar
using MathematicalT = BatchOperationT;        // what every op computes in

// How many instances one MathematicalT holds -- the Stride every batched
// traversal walks at, and so how many targets one PairTraversal call pairs a
// source against.
inline constexpr std::size_t kLanes = util::LaneCountOf<MathematicalT>();

// --- Math ---
using Scalar = math::Scalar<MathematicalT>;
using Vector3 = math::Vector3<MathematicalT>;
using Vector6 = math::Vector6<MathematicalT>;
using Matrix3x3 = math::Matrix<MathematicalT, 3, 3>;
using Matrix6x6 = math::Matrix<MathematicalT, 6, 6>;
using Quaternion = math::Quaternion<MathematicalT>;
using Mat6Mask = math::ActivationMask<util::MaskStorageFor<MathematicalT>, 6>;

// One bit per lane of a MathematicalT, packed into a plain int32 rather than
// a batch -- what a whole batch's worth of per-lane yes/no answers packs into
// (a compare's movemask, a GPU warp ballot), e.g. one word per lane group of
// a pair pass (see policy::indexing::GroupIndexing).
using LaneMask = math::ActivationMask<std::int32_t, kLanes>;
static_assert(
    util::LaneCountOf<util::MaskStorageFor<MathematicalT>>() == kLanes,
    "Int32 mask lanes must line up one-to-one with MathematicalT's lanes, "
    "or their movemask bits won't AND with a float compare's."
);

// --- Spatial ---
using Transform = spatial::Transform<MathematicalT>;
using Position = spatial::SpatialPosition<MathematicalT>;
using Velocity = spatial::SpatialVelocity<MathematicalT>;
using Acceleration = spatial::SpatialAcceleration<MathematicalT>;
using Momentum = spatial::SpatialMomentum<MathematicalT>;
using Force = spatial::SpatialForce<MathematicalT>;
using Inertia = spatial::Inertia<MathematicalT>;

template <bool Inverted>
using InertiaOperator = spatial::InertiaOperator<MathematicalT, Inverted>;

// --- Geometry ---
using Barrel = geometry::Barrel<MathematicalT>;
using Box = geometry::Box<MathematicalT>;
using Rectangle = geometry::Rectangle<MathematicalT>;
using Segment = geometry::Segment<MathematicalT>;

// --- Additional ---
using MotionSubspace = Matrix6x6;

// How each domain type is laid out in a field: its assembler, for any scalar.

template <typename T>
using ScalarAssembler = engine::assembly::
    Assembler<math::Scalar, T, engine::assembly::RepeatTypes<1>>;
static_assert(engine::assembly::BatchAssemblerLike<ScalarAssembler<float>>);
static_assert(engine::assembly::BatchAssemblerLike<
              ScalarAssembler<std::int32_t>>);

template <typename T>
using Vector3Assembler = engine::assembly::
    Assembler<math::Vector3, T, engine::assembly::RepeatTypes<3>>;
static_assert(engine::assembly::BatchAssemblerLike<Vector3Assembler<float>>);

template <typename T>
using Vector6Assembler = engine::assembly::
    Assembler<math::Vector6, T, engine::assembly::RepeatTypes<6>>;
static_assert(engine::assembly::BatchAssemblerLike<Vector6Assembler<float>>);

template <typename T, std::size_t M, std::size_t N>
using MatrixAssembler = engine::assembly::Assembler<
    math::MatrixFor<M, N>::template Target,
    T,
    engine::assembly::RepeatTypes<M * N>>;
static_assert(engine::assembly::BatchAssemblerLike<
              MatrixAssembler<float, 3, 4>>);

template <typename T>
using Matrix6x6Assembler = engine::assembly::
    Assembler<math::Matrix6x6, T, engine::assembly::RepeatTypes<36>>;
static_assert(engine::assembly::BatchAssemblerLike<Matrix6x6Assembler<float>>);

template <typename T>
using Matrix3x3Assembler = engine::assembly::
    Assembler<math::Matrix3x3, T, engine::assembly::RepeatTypes<9>>;
static_assert(engine::assembly::BatchAssemblerLike<Matrix3x3Assembler<float>>);

template <typename T>
using Matrix2x2Assembler = engine::assembly::
    Assembler<math::Matrix2x2, T, engine::assembly::RepeatTypes<4>>;
static_assert(engine::assembly::BatchAssemblerLike<Matrix2x2Assembler<float>>);

template <typename T>
using QuaternionAssembler = engine::assembly::
    Assembler<math::Quaternion, T, engine::assembly::RepeatTypes<4>>;
static_assert(engine::assembly::BatchAssemblerLike<QuaternionAssembler<float>>);

// An N-bit mask field. PairedT is the plain scalar its Algorithm's other
// fields use; the mask stores a same-width integer (util::MaskStorageFor), so
// its batch lane count matches theirs and one batch group never splits in
// two.
template <std::size_t N, typename PairedT = std::int32_t>
using ActivationMaskAssembler = engine::assembly::Assembler<
    math::ActivationMaskFor<N>::template Target,
    util::MaskStorageFor<PairedT>,
    engine::assembly::RepeatTypes<1>>;
static_assert(engine::assembly::BatchAssemblerLike<ActivationMaskAssembler<8>>);

template <typename T>
using TransformAssembler = engine::assembly::Assembler<
    spatial::Transform,
    T,
    Vector3Assembler<T>,
    QuaternionAssembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<TransformAssembler<float>>);

template <typename T>
using SpatialPositionAssembler = engine::assembly::
    Assembler<spatial::SpatialPosition, T, Vector6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              SpatialPositionAssembler<float>>);

template <typename T>
using SpatialVelocityAssembler = engine::assembly::
    Assembler<spatial::SpatialVelocity, T, Vector6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              SpatialVelocityAssembler<float>>);

template <typename T>
using SpatialAccelerationAssembler = engine::assembly::
    Assembler<spatial::SpatialAcceleration, T, Vector6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              SpatialAccelerationAssembler<float>>);

template <typename T>
using SpatialMomentumAssembler = engine::assembly::
    Assembler<spatial::SpatialMomentum, T, Vector6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              SpatialMomentumAssembler<float>>);

template <typename T>
using SpatialForceAssembler =
    engine::assembly::Assembler<spatial::SpatialForce, T, Vector6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              SpatialForceAssembler<float>>);

// Leaves in the (mass, h, Ixx, Iyy, Izz, Ixy, Ixz, Iyz) constructor's order,
// which Inertia::ToTuple() must match for Read and Write to round-trip.
template <typename T>
using InertiaAssembler = engine::assembly::Assembler<
    spatial::Inertia,
    T,
    T,
    Vector3Assembler<T>,
    engine::assembly::RepeatTypes<6>>;
static_assert(engine::assembly::BatchAssemblerLike<InertiaAssembler<float>>);

template <typename T>
using InertiaOperatorAssembler = engine::assembly::
    Assembler<spatial::ArticulatedInertiaOperator, T, Matrix6x6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              InertiaOperatorAssembler<float>>);

template <typename T>
using InvertedInertiaOperatorAssembler = engine::assembly::Assembler<
    spatial::InvertedArticulatedInertiaOperator,
    T,
    Matrix6x6Assembler<T>>;
static_assert(engine::assembly::BatchAssemblerLike<
              InvertedInertiaOperatorAssembler<float>>);

// Shapes fixed at compile time: what sizes fields and sets memory layout.

// Contacts the sphere-swept box pair's Op writes per body pair: fixed,
// MJX-style, so every lane writes the same count, masked by kContactActive.
// Four, MJX's box-box count: a face-on manifold fills up to four; anything
// else fills only the first.
inline constexpr std::size_t kSweptBoxContactSlots = 4;

// Collision groups, the bit width of kCollisionGroup and kCollisionMask: 16,
// so "every group" is 65535 in scene data, which is read as a double and
// narrowed to int32.
inline constexpr std::size_t kCollisionGroupCount = 16;

// Pyramid edges per condim-3 contact: (n + mu t1, n - mu t1, n + mu t2,
// n - mu t2), mj_instantiateContact's own order.
inline constexpr std::size_t kPyramidEdges = 4;

// A joint's six coordinates, one per DOF, and which of them are limited:
// the joint limit rows' shapes, which the contact solver reads too.
using JointCoordinatesAssembler = MatrixAssembler<ScalarOperationT, 6, 1>;
// Which of a joint's six DOFs, one bit each.
using JointMaskAssembler = ActivationMaskAssembler<6, ScalarOperationT>;

// One bit per (slot, lane), bit (k * kLanes + t) for slot k of target lane
// t, packed into one int32 word per lane group of pairs the same
// way kBoundsOverlap packs one bit per lane.
using ContactActiveMask =
    math::ActivationMask<std::int32_t, kLanes * kSweptBoxContactSlots>;
static_assert(
    kLanes * kSweptBoxContactSlots <= 32,
    "Every (slot, lane) contact bit must fit in one int32 word -- a wider "
    "SIMD target needs fewer slots or a wider mask word."
);

// One value per joint DOF: row k is DOF k, column k of the joint's subspace
// S (and component k of its qd).
using JointCoordinates = math::Matrix<MathematicalT, 6, 1>;

}  // namespace achilles::algorithms