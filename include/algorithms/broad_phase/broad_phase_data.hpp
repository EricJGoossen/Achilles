// The broad phase: its fields, their traits and its view.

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
#include "util/simd_ops.hpp"

namespace achilles::algorithms::broad_phase {

// A body's collision groups, or the groups it collides with: one bit per
// group, per lane.
using CollisionGroupMask = math::
    ActivationMask<util::MaskStorageFor<MathematicalT>, kCollisionGroupCount>;

// The broad phase's fields: the first collision Algorithm. Each tick it bounds
// every body's one shape, a sphere-swept box (a sphere, capsule, box or
// rounded box), with a world-axis-aligned box as center and half-extents, and
// marks which candidate pairs' bounds overlap. The narrow phase reads its
// shape, world shape pose and kBoundsOverlap through shared slots. A body
// giving no shape is a point at its origin with no groups, so it never
// collides.
enum class BroadPhaseField : uint8_t {
  // --- Model/kinematic inputs ---
  kWorldTransform,    // x_world -- ABA's own kWorldTransform, read-only here
  kCollisionPose,     // x_shape (the shape's frame, in the body's own)
  kCollisionExtents,  // h (inner box half-extents, along the shape's axes)
  kCollisionRadius,   // r (sweep radius around the inner box)
  kCollisionMargin,   // m (bound inflation, on every world axis)
  kCollisionGroup,    // groups this body belongs to
  kCollisionMask,     // groups this body collides with

  // --- Broad-phase outputs ---
  kWorldShapePose,     // x_world x_shape (the shape's frame, in the world)
  kWorldBoundCenter,   // c_world
  kWorldBoundExtents,  // h_world (half-extents, along the world axes)
  kBoundsOverlap,      // per lane group of pairs, overlap bits

  kCount
};
static_assert(engine::spec::FieldEnumLike<BroadPhaseField>);

// How each BroadPhaseField is stored (the specializations below). Every body
// field shares ABA's TopologicalOrdering, so row i of each refers to the same
// joint.
// Example: BroadPhaseFieldTraits<BroadPhaseField::kBoundsOverlap>::Indexing
template <BroadPhaseField F>
struct BroadPhaseFieldTraits;

// x_world: ABA's kWorldTransform block, never written here.
// Example: auto x_world = view.Field<BroadPhaseField::kWorldTransform>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kWorldTransform> {
  // SharedAs = WorldTransformSlot so this is ABA's own kWorldTransform
  // block (aba_data.hpp), not a private, unconnected copy -- nothing in
  // algorithms::broad_phase itself ever writes it.
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = WorldTransformSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// x_shape, loaded: places the shape in the body, so a capsule can lie along
// any axis. Zero when absent, read as identity.
// Example: auto x_shape = view.Field<BroadPhaseField::kCollisionPose>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kCollisionPose> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = CollisionPoseSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_pose";
};
// h, loaded: the inner box's half-extents.
// Example: auto h = view.Field<BroadPhaseField::kCollisionExtents>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kCollisionExtents> {
  using Assembler = Vector3Assembler<ScalarOperationT>;
  using SharedAs = CollisionExtentsSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_extents";
};
// r, loaded: the sweep radius around the inner box.
// Example: auto r = view.Field<BroadPhaseField::kCollisionRadius>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kCollisionRadius> {
  using Assembler = ScalarAssembler<ScalarOperationT>;
  using SharedAs = CollisionRadiusSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_radius";
};
// MuJoCo's geom margin, loaded: inflates the bound, so a pair becomes a
// candidate before it touches.
// Example: auto m = view.Field<BroadPhaseField::kCollisionMargin>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kCollisionMargin> {
  using Assembler = ScalarAssembler<ScalarOperationT>;
  using SharedAs = CollisionMarginSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "collision_margin";
};
// The groups a body belongs to, loaded. A pair is tested only when each one's
// group meets the other's mask; a body with none never collides.
// Example: auto group = view.Field<BroadPhaseField::kCollisionGroup>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kCollisionGroup> {
  using Assembler = ActivationMaskAssembler<kCollisionGroupCount>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName =
      row_sets::CollisionMaskFields::kGroup;
};
// The groups a body collides with, loaded.
// Example: auto mask = view.Field<BroadPhaseField::kCollisionMask>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kCollisionMask> {
  using Assembler = ActivationMaskAssembler<kCollisionGroupCount>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName =
      row_sets::CollisionMaskFields::kMask;
};
// x_world x_shape, shared with the narrow phase so it needn't recompose it.
// Example: auto x = view.Field<BroadPhaseField::kWorldShapePose>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kWorldShapePose> {
  using Assembler = TransformAssembler<ScalarOperationT>;
  using SharedAs = WorldShapePoseSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// The bound's center, private.
// Example: auto c = view.Field<BroadPhaseField::kWorldBoundCenter>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kWorldBoundCenter> {
  using Assembler = Vector3Assembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// The bound's half-extents, private.
// Example: auto h_world = view.Field<BroadPhaseField::kWorldBoundExtents>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kWorldBoundExtents> {
  using Assembler = Vector3Assembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
};
// One LaneMask word per lane group of CollisionPairs (GroupIndexing): bit t
// set when lane t's pair passes the filter and overlaps. Shared with the
// narrow phase.
// Example: auto overlap = view.Field<BroadPhaseField::kBoundsOverlap>();
template <>
struct BroadPhaseFieldTraits<BroadPhaseField::kBoundsOverlap> {
  using Assembler = ActivationMaskAssembler<kLanes>;
  using SharedAs = BoundsOverlapSlot;
  using Ordering = row_sets::CollisionPairs;
  using Indexing = policy::indexing::GroupIndexing<kLanes>;
  using Layout = policy::layout::PlanarLayout;
};
static_assert(engine::spec::
                  FieldTraitsLike<BroadPhaseField, BroadPhaseFieldTraits>);

// The broad phase's View.
using BroadPhaseView =
    engine::view::ViewFactory<BroadPhaseField, BroadPhaseFieldTraits>;
static_assert(engine::spec::ViewLike<BroadPhaseView, BroadPhaseField>);

// The topology the broad phase's body rows follow.
using BroadPhaseTopology = domain::topology::JointTopology;
static_assert(domain::topology::TopologyLike<BroadPhaseTopology>);

// The broad phase, as hosted (registry.hpp).
using BroadPhaseAlgorithm =
    engine::Algorithm<BroadPhaseField, BroadPhaseFieldTraits>;
static_assert(engine::AlgorithmLike<BroadPhaseAlgorithm>);

}  // namespace achilles::algorithms::broad_phase
