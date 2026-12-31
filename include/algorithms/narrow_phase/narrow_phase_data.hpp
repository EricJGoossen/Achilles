// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The narrow phase: its fields, their traits and its view.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "algorithms/row_sets/collision_pairs.hpp"
#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/math/activation_mask.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/transform.hpp"
#include "domain/topology/joint_topology.hpp"
#include "domain/topology/topology_contract.hpp"
#include "engine/algorithm.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/indexing/base_indexing.hpp"
#include "policy/indexing/global_indexing.hpp"
#include "policy/indexing/group_indexing.hpp"
#include "policy/indexing/row_indexing.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::narrow_phase {

// A pair's signed distance per slot: slot k is row k.
using ContactDistances = math::Matrix<MathematicalT, kSweptBoxContactSlots, 1>;
// A pair's contact point per slot: slot k is column k.
using ContactPoints = math::Matrix<MathematicalT, 3, kSweptBoxContactSlots>;

// The narrow phase's fields: the second collision Algorithm. For every pair
// the broad phase marked in kBoundsOverlap, it computes where and how deeply
// the shapes touch, up to kSweptBoxContactSlots contacts per pair, reading the
// broad phase's shapes and world poses through shared slots. Dense and masked:
// every lane is computed, and kContactActive says which are real. Another
// shape type would bring its own Op writing these same outputs, chosen by
// grouping pairs by type, as MJX does.
enum class NarrowPhaseField : uint8_t {
  // --- Broad-phase inputs (shared, read-only here) ---
  kWorldShapePose,    // x: the shape's frame, in the world
  kCollisionExtents,  // h: inner box half-extents, m, on the shape's axes
  kCollisionRadius,   // r: sweep radius around the inner box, m
  kCollisionMargin,   // m: contact margin, m
  kBoundsOverlap,     // per lane group of pairs, candidate bits

  // --- Model input ---
  kCollisionCrown,  // R: side's arc radius, m; 0 for a straight side

  // --- Narrow-phase outputs ---
  kContactNormal,    // n: world unit vector, source -> target
  kContactDistance,  // d_k: signed surface distance per slot, m
  kContactPoint,     // p_k: world point per slot, m
  kContactActive,    // per lane group of pairs, (slot, lane) bits

  kCount
};
static_assert(engine::spec::FieldEnumLike<NarrowPhaseField>);

// How each NarrowPhaseField is stored (the specializations below). Per-body
// fields share the broad phase's TopologicalOrdering rows; per-pair ones are
// ordered by CollisionPairs.
// Example: NarrowPhaseFieldTraits<NarrowPhaseField::kContactActive>::Indexing
template <NarrowPhaseField F>
struct NarrowPhaseFieldTraits;

// x: the broad phase's kWorldShapePose block, composed there once per tick.
// Example: auto x = view.Field<NarrowPhaseField::kWorldShapePose>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kWorldShapePose> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = WorldShapePoseSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// h: the broad phase's kCollisionExtents block.
// Example: auto h = view.Field<NarrowPhaseField::kCollisionExtents>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kCollisionExtents> {
  using Assembler = Vector3Assembler<ScalarOperationT>;
  using SharedAs = CollisionExtentsSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_extents";
};
// r: the broad phase's kCollisionRadius block.
// Example: auto r = view.Field<NarrowPhaseField::kCollisionRadius>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kCollisionRadius> {
  using Assembler = ScalarAssembler<ScalarOperationT>;
  using SharedAs = CollisionRadiusSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_radius";
};
// m: the broad phase's kCollisionMargin block.
// Example: auto m = view.Field<NarrowPhaseField::kCollisionMargin>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kCollisionMargin> {
  using Assembler = ScalarAssembler<ScalarOperationT>;
  using SharedAs = CollisionMarginSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_margin";
};
// R: above 0, the shape is a barrel (domain/geometry/barrel.hpp): the capsule
// its z half-extent and radius give, with its side bent to an arc of radius R.
// The barrel lies inside that capsule, so the broad phase's bound holds it.
// Example: auto crown = view.Field<NarrowPhaseField::kCollisionCrown>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kCollisionCrown> {
  using Assembler = ScalarAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_crown";
};
// The broad phase's candidate bits, read-only here.
// Example: auto candidate = view.Field<NarrowPhaseField::kBoundsOverlap>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kBoundsOverlap> {
  using Assembler = ActivationMaskAssembler<kLanes>;
  using SharedAs = BoundsOverlapSlot;
  using Ordering = row_sets::CollisionPairs;
  using Indexing = policy::indexing::GroupIndexing<kLanes>;
  using Layout = policy::layout::PlanarLayout;
};
// Each slot's signed surface distance: positive while separated, negative by
// the penetration depth. Shared with the contact solver.
// Example: auto d = view.Field<NarrowPhaseField::kContactDistance>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kContactDistance> {
  using Assembler = MatrixAssembler<ScalarOperationT, kSweptBoxContactSlots, 1>;
  using SharedAs = ContactDistanceSlot;
  using Ordering = row_sets::CollisionPairs;
  using Layout = policy::layout::PlanarLayout;
};
// The pair's world unit normal, source toward target: the direction pushing
// them apart moves the target. One per pair, shared by every slot, as in MJX.
// Example: auto n = view.Field<NarrowPhaseField::kContactNormal>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kContactNormal> {
  using Assembler = Vector3Assembler<ScalarOperationT>;
  using SharedAs = ContactNormalSlot;
  using Ordering = row_sets::CollisionPairs;
  using Layout = policy::layout::PlanarLayout;
};
// Each slot's world point midway between the surfaces along the normal, where
// the contact force acts on both.
// Example: auto p = view.Field<NarrowPhaseField::kContactPoint>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kContactPoint> {
  using Assembler = MatrixAssembler<ScalarOperationT, 3, kSweptBoxContactSlots>;
  using SharedAs = ContactPointSlot;
  using Ordering = row_sets::CollisionPairs;
  using Layout = policy::layout::PlanarLayout;
};
// One word per lane group of pairs (ContactActiveMask): bit k * kLanes + t set
// when lane t's pair was a candidate and slot k is a real contact within the
// pair's margin. Clear slots mean nothing.
// Example: auto active = view.Field<NarrowPhaseField::kContactActive>();
template <>
struct NarrowPhaseFieldTraits<NarrowPhaseField::kContactActive> {
  using Assembler = ActivationMaskAssembler<kLanes * kSweptBoxContactSlots>;
  using SharedAs = ContactActiveSlot;
  using Ordering = row_sets::CollisionPairs;
  using Indexing = policy::indexing::GroupIndexing<kLanes>;
  using Layout = policy::layout::PlanarLayout;
};
static_assert(engine::spec::
                  FieldTraitsLike<NarrowPhaseField, NarrowPhaseFieldTraits>);

// The narrow phase's View.
using NarrowPhaseView =
    engine::view::ViewFactory<NarrowPhaseField, NarrowPhaseFieldTraits>;
static_assert(engine::spec::ViewLike<NarrowPhaseView, NarrowPhaseField>);

// The topology the narrow phase's body rows follow.
using NarrowPhaseTopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<NarrowPhaseTopology>);

// The narrow phase, as hosted (registry.hpp).
using NarrowPhaseAlgorithm =
    engine::Algorithm<NarrowPhaseField, NarrowPhaseFieldTraits>;
static_assert(engine::AlgorithmLike<NarrowPhaseAlgorithm>);

}  // namespace achilles::algorithms::narrow_phase
