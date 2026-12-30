// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Runs a list of passes in order.

#pragma once

#include <tuple>
#include <type_traits>
#include <utility>

#include "engine/op_invoker/op_initializer.hpp"
#include "engine/op_invoker/op_invoker.hpp"
#include "engine/spec/arg_data.hpp"
#include "engine/spec/op_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "policy/traversal/base_traversal.hpp"
#include "policy/traversal/global_traversal.hpp"
#include "policy/traversal/pair_traversal.hpp"
#include "policy/traversal/row_traversal.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::op_invoker {

// One Op, walked by one Traversal: a pass. Step runs a pack of these back to
// back, so an algorithm's outer loop is just its ordered list of passes. The
// traversal is never defaulted.
// Example: OpWalk<PropagateVelocityOp, TreeTraversal<kForward, kLanes>>
template <spec::OpLike Op, policy::traversal::TraversalLike Traversal>
struct OpWalk {
  using OpType = Op;                // the math
  using TraversalType = Traversal;  // the walk
};

// Guarantees T is a pass: an OpLike OpType and a TraversalLike TraversalType.
template <typename T>
concept OpWalkLike =
    requires {
      typename T::OpType;
      typename T::TraversalType;
    } && spec::OpLike<typename T::OpType> &&
    policy::traversal::TraversalLike<typename T::TraversalType>;

// Runs one pass: Initialize once at the base row if the Op has one (seeding
// what its root iteration reads as a parent), then the traversal's Apply. The
// Op is borrowed, never copied.
//
// PassT: the pass.
// View: the View the Op runs over.
// Args: what the Step was given after the view.
// view: the View.
// op: the pass's Op.
// args: the traversal's rows, and anything else.
// Example: RunPass<OpWalk<Op, Traversal>>(view, op, topology);
template <OpWalkLike PassT, typename View, typename... Args>
  requires spec::OpFitsViewLike<typename PassT::OpType, View>
void RunPass(
    View& view, const typename PassT::OpType& op, const Args&... args
) {
  OpInvoker<typename PassT::OpType, View> invoker(view, op);
  if constexpr (spec::OpHasInit<typename PassT::OpType>) {
    PassT::TraversalType::InitOp(invoker, args...);
  }
  PassT::TraversalType::Apply(invoker, args...);
}

// Pairs each pass with the Op instance to run it with -- one carrying real
// configuration, say. No default constructor: every pass is given a real
// instance.
// Example: Ops<OpWalk<A, T>, OpWalk<B, T>>{A(config), B{}}
template <OpWalkLike... Passes>
struct Ops {
  using PassList = util::TypeList<Passes...>;  // its passes, in order

  // Each pass's Op, in pass order.
  //
  // ops: the instances.
  // Example: Ops<OpWalk<KickOp, Linear>>{KickOp(dt)}
  explicit Ops(typename Passes::OpType... ops)
      : instances_(std::move(ops)...) {}

  // The Op instances, in pass order (JoinOps).
  const std::tuple<typename Passes::OpType...>& Instances() const {
    return instances_;
  }

 private:
  std::tuple<typename Passes::OpType...> instances_;  // one per pass

  // Step runs its instances.
  template <OpWalkLike... P, typename View, typename... Args>
    requires(spec::OpFitsViewLike<typename P::OpType, View> && ...)
  friend void Step(const Ops<P...>& ops, View view, const Args&... args);
};

// Runs every pass in order over one View: one Step's whole loop. Passes is
// deduced from `ops`, so a call names no template arguments.
//
// Passes: the passes.
// View: the View.
// Args: everything the passes' traversals take: a topology, a count, pairs.
// ops: the passes and their Ops.
// view: the View.
// args: what each traversal is handed, whole.
// Example: engine::op_invoker::Step(Ops<...>{...}, view, topology);
template <OpWalkLike... Passes, typename View, typename... Args>
  requires(spec::OpFitsViewLike<typename Passes::OpType, View> && ...)
void Step(const Ops<Passes...>& ops, View view, const Args&... args) {
  std::apply(
      [&](const auto&... op_values) {
        (RunPass<Passes>(view, op_values, args...), ...);
      },
      ops.instances_
  );
}

// Every Ops' passes, in order, as one Ops, so a Step built from several lists
// (one per segment, say) is still one Step call.
//
// Passes: the first's passes.
// Rest: more Ops.
// first: the first passes.
// rest: the rest, in order.
// Returns: one Ops of them all.
// Example: Step(JoinOps(ReadOps(), ObserveOps()), view, rows, scene);
template <OpWalkLike... Passes, typename... Rest>
auto JoinOps(const Ops<Passes...>& first, const Rest&... rest) {
  using Joined = util::ApplyT<
      Ops,
      util::ConcatT<util::TypeList<Passes...>, typename Rest::PassList...>>;
  return std::make_from_tuple<Joined>(
      std::tuple_cat(first.Instances(), rest.Instances()...)
  );
}

// Keeps every type: SegmentOps' default filter.
// Example: SegmentOps<ReadOp, Kinds, LinkedSegmentTraversal>(dt)
template <typename T>
struct KeepAll : std::true_type {};

namespace detail {

// Segment K's pass -- Op<T> over TraversalAt<K> -- or none when Keep
// rejects T. A struct rather than a conditional, so a rejected T's Op is
// never named.
template <
    // Segment K's pass -- Op<T> over TraversalAt<K> -- or none when Keep
    // rejects T. A struct rather than a conditional, so a rejected T's Op is
    // never named. Example: detail::SegmentPass<ReadOp, Traversal, Encoder, 0,
    // true>::Type
    template <typename>
    class Op,
    template <size_t>
    class TraversalAt,
    typename T,
    size_t K,
    bool Kept>
struct SegmentPass {
  using Type = util::TypeList<>;  // no pass

  // A rejected type's (no) Op.
  //
  // Returns: an empty tuple.
  // Example: SegmentPass<...>::Make(dt)
  template <typename... Args>
  static std::tuple<> Make(const Args&... /*args*/) {
    return {};
  }
};

// A kept type's pass: Op<T> over segment K.
template <
    template <typename>
    class Op,
    template <size_t>
    class TraversalAt,
    typename T,
    size_t K>
struct SegmentPass<Op, TraversalAt, T, K, true> {
  using Type = util::TypeList<OpWalk<Op<T>, TraversalAt<K>>>;  // its pass

  // A kept type's Op, built from `args`.
  //
  // Args: Op<T>'s constructor arguments.
  // args: the arguments.
  // Returns: the Op.
  // Example: SegmentPass<...>::Make(dt)
  template <typename... Args>
  static std::tuple<Op<T>> Make(const Args&... args) {
    return {Op<T>(args...)};
  }
};

template <
    template <typename>
    // Every segment's pass, for each type of List (SegmentOpsFor below).
    class Op,
    template <size_t>
    class TraversalAt,
    template <typename>
    class Keep,
    typename List,
    typename Segments>
struct SegmentOpsFor;

template <
    template <typename>
    // The Ops of every kept type of List, each over its own segment index.
    class Op,
    template <size_t>
    class TraversalAt,
    template <typename>
    class Keep,
    typename... Ts,
    size_t... Ks>
struct SegmentOpsFor<
    Op,
    TraversalAt,
    Keep,
    util::TypeList<Ts...>,
    std::index_sequence<Ks...>> {
  using Type = util::ApplyT<
      Ops,
      util::ConcatT<
          typename SegmentPass<Op, TraversalAt, Ts, Ks, Keep<Ts>::value>::
              Type...>>;

  // Every kept type's Op, each built from `args`.
  //
  // Args: every Op's constructor arguments.
  // args: the arguments.
  // Returns: the Ops.
  // Example: SegmentOpsFor<...>::Make(dt)
  template <typename... Args>
  static Type Make(const Args&... args) {
    return std::make_from_tuple<Type>(std::tuple_cat(
        SegmentPass<Op, TraversalAt, Ts, Ks, Keep<Ts>::value>::Make(args...)...
    ));
  }
};

}  // namespace detail

// One pass per type T_K of List that Keep accepts, each running Op<T_K>
// over only segment K of the topology (TraversalAt<K> -- e.g.
// LinkedSegmentTraversal, or LinkedSegmentScanTraversal to pair it against
// a second layout) -- for an algorithm whose rows are a
// policy::ordering::ListOrdering of List, where each list's entries get an Op
// written for that list alone. A type Keep rejects gets no pass, and the
// rest keep their own segment index. Every Op is built from the same
// `args`. Hand the result to Step like any Ops (JoinOps to run several).
template <
    // One pass per type T_K of List that Keep accepts, each running Op<T_K>
    // over only segment K (TraversalAt<K>): for an algorithm over a
    // ListOrdering of List, each list running an Op written for it alone.
    // Rejected types get no pass; the rest keep their segment index. Every Op
    // is built from `args`.
    //
    // Op: the per-type Op template.
    // List: the segment types, in segment order.
    // TraversalAt: the per-segment traversal template.
    // Keep: which types get a pass.
    // Args: every Op's constructor arguments.
    // args: the arguments.
    // Returns: the Ops.
    // Example: SegmentOps<ReadOp, SensorKinds, LinkedSegmentTraversal>(dt)
    template <typename>
    class Op,
    typename List,
    template <size_t>
    class TraversalAt,
    template <typename> class Keep = KeepAll,
    typename... Args>
auto SegmentOps(const Args&... args) {
  return detail::SegmentOpsFor<
      Op,
      TraversalAt,
      Keep,
      List,
      std::make_index_sequence<util::kSizeV<List>>>::Make(args...);
}

}  // namespace achilles::engine::op_invoker
