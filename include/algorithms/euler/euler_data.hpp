// Semi-implicit Euler: the velocity kick, then the position update, over
// ABA's own joint state.
#pragma once

#include <cstdint>
#include <string_view>

#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/spatial/dual.hpp"
#include "engine/algorithm.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"

namespace achilles::algorithms::euler {

enum class EulerField : uint8_t {
  // --- Model/kinematic inputs ---
  kJointSubspace,      // S
  kJointAcceleration,  // qdd
  // --- Mutated in place: integrator output, next step's kinematic input ---
  kJointVelocity,  // qd
  kJointPosition,  // q
  kCount
};
static_assert(engine::spec::FieldEnumLike<EulerField>);

template <EulerField F>
struct EulerFieldTraits;

// Every field is ABA's own block, shared through its slot, so the kick reads
// the qdd ABA just solved and the position update moves the q ABA reads next.
template <>
struct EulerFieldTraits<EulerField::kJointSubspace> {
  // SharedAs = JointSubspaceSlot so this is ABA's own kJointSubspace
  // block (aba_data.hpp), not a private, unconnected copy.
  using Assembler = Matrix6x6Assembler<ScalarOperationT>;
  using SharedAs = JointSubspaceSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_subspace";
};

template <>
struct EulerFieldTraits<EulerField::kJointAcceleration> {
  // SharedAs = JointAccelerationSlot so this is ABA's own kJointAcceleration
  // block (aba_data.hpp), not a private, unconnected copy -- otherwise
  // ABA's computed qdd would never actually reach this Op.
  using Assembler = algorithms::SpatialAccelerationAssembler<ScalarOperationT>;
  using SharedAs = JointAccelerationSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_acceleration";
};

template <>
struct EulerFieldTraits<EulerField::kJointVelocity> {
  // SharedAs = JointVelocitySlot so this is the same block ABA reads as
  // qd and the position update reads, after the kick integrates it.
  using Assembler = algorithms::SpatialVelocityAssembler<ScalarOperationT>;
  using SharedAs = JointVelocitySlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_velocity";
};

template <>
struct EulerFieldTraits<EulerField::kJointPosition> {
  // SharedAs = JointPositionSlot so this Op is mutating ABA's own
  // kJointPosition block, not a private, unconnected copy.
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using SharedAs = JointPositionSlot;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "joint_position";
};
static_assert(engine::spec::FieldTraitsLike<EulerField, EulerFieldTraits>);

using EulerView = engine::view::ViewFactory<EulerField, EulerFieldTraits>;
static_assert(engine::spec::ViewLike<EulerView, EulerField>);

using EulerAlgorithm = engine::Algorithm<EulerField, EulerFieldTraits>;
static_assert(engine::AlgorithmLike<EulerAlgorithm>);

}  // namespace achilles::algorithms::euler
