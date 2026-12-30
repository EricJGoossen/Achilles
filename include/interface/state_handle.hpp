// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A raw handle on one sim quantity at one joint.
// Doc: docs/code/interface_state_handle.md

#pragma once

#include <concepts>
#include <cstddef>
#include <type_traits>
#include <utility>

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/attachment/attachment_ops.hpp"
#include "algorithms/attachment/attachment_step.hpp"
#include "algorithms/attachment_kinds/attachment_bindings.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "engine/assembly/assembler.hpp"
#include "engine/context/sim_context.hpp"
#include "interface/state_quantities.hpp"

namespace achilles::interface {

class Simulation;

namespace detail {

// The field of the running sim holding a bound quantity
// (attachment_bindings.hpp): another Algorithm's field as it is. Only the
// handle names it.
// Example: detail::FieldOfT<quantity::JointPosition>::kField
template <typename Bound>
struct FieldOfBound {
  using Source = typename Bound::Source;
  static constexpr auto kField = Bound::kField;
};
// An attachment's own input: the attachments' field holding it.
// Example: detail::FieldOfT<quantity::VisualPose>::Source
template <typename Quantity>
struct FieldOfBound<algorithms::attachment_kinds::OwnInput<Quantity>> {
  using Source = algorithms::attachment::AttachmentAlgorithm;
  static constexpr auto kField = algorithms::attachment::kOwnFieldOf<Quantity>;
};
// The field holding quantity Q.
template <typename Q>
using FieldOfT = FieldOfBound<algorithms::attachment_kinds::BoundInputT<Q>>;

}  // namespace detail

// One joint's value of one sim quantity S (state_quantities.hpp), read and
// written in place from outside the sim. Found once (Simulation::State) and
// kept; copies share the value, valid until the Simulation is destroyed or
// re-Init()ed. A raw, unsynchronized view for debugging and logging: use it
// only between Step()s, on the stepping thread; a truth sensor is the
// synchronized way. StateHandle<const S> only reads, and a writable handle
// converts to one.
// Example: auto q = sim.State<quantity::JointPosition>({"arm", "elbow", 0});
template <typename S>
  requires kReadableV<std::remove_const_t<S>>
class StateHandle {
  using Spec = std::remove_const_t<S>;
  using FieldT = detail::FieldOfT<Spec>;
  using Source = typename FieldT::Source;
  using View = typename Source::View;
  static constexpr auto kField = FieldT::kField;
  using Traits =
      algorithms::attachment_kinds::detail::SourceTraitsOf<Source, kField>;
  // What a row of the field reads and writes as: the sim's scalar.
  using Shape = typename Traits::Type::Assembler::ScalarType;

 public:
  // The quantity it's a handle on.
  using Quantity = Spec;
  // The field's value, as the sim keeps it (e.g. Transform<float> for a
  // joint's position).
  using Value = engine::assembly::AssembledT<typename Traits::Type::Assembler>;
  // What Write() takes (writable_handle.hpp): the value itself.
  using Written = Value;
  // Whether this handle may write.
  static constexpr bool kWritable = !std::is_const_v<S>;

  // The read-only handle on a writable handle's value.
  //
  // Other: the writable handle's quantity.
  // writable: the handle.
  // Example: StateHandle<const quantity::JointPosition> view(q);
  template <typename Other>
    requires(!kWritable && std::same_as<const Other, S> &&
             !std::is_const_v<Other>)
  explicit StateHandle(const StateHandle<Other>& writable)
      : view_(writable.view_), row_(writable.row_) {}

  // The value as the last Step() left it. A value the sim works out each tick
  // (a world pose) is as of that step's start: one step behind the joint state
  // read beside it.
  //
  // Returns: the value.
  // Example: Transform<float> pose = q.Read();
  Value Read() const { return view_.template Load<kField, Shape>(row_); }

  // Replaces the value at once; the sim moves on from it at the next Step(),
  // when what it derives (poses, contacts, readings) catches up. Nothing checks
  // the sim can stand it, and a run reproduces only if its writes do.
  //
  // value: the new value.
  // Example: q.Write(Transform<float>::Identity());
  void Write(const Value& value) const
    requires kWritable
  {
    view_.template Store<kField, Shape>(row_, value);
  }

 private:
  // Made only by Simulation::State, from a joint's address: which row of
  // the sim's field that is stays inside the handle.
  friend class Simulation;
  template <typename T>
    requires kReadableV<std::remove_const_t<T>>
  friend class StateHandle;

  // The handle on row `row` of S's field, a joint's row from the sim's
  // per-joint layout. Only Simulation::State makes one.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // row: the joint's row.
  // Returns: the handle.
  // Example: return StateHandle::At(context, row);
  template <engine::context::SimContextLike SimStateT>
  static StateHandle At(const SimStateT& sim_state, std::size_t row) {
    return StateHandle(sim_state.template ViewFor<Source>(), row);
  }

  // A handle on `row` of the field `view` holds.
  //
  // view: the field's Algorithm's View.
  // row: the joint's row.
  // Example: StateHandle(view, row)
  StateHandle(View view, std::size_t row) : view_(std::move(view)), row_(row) {}

  View view_;        // the field's Algorithm's View
  std::size_t row_;  // the joint's row
};

}  // namespace achilles::interface
