// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One leaf of a field: a record read and written whole.

#pragma once

#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>
#include <xsimd/xsimd.hpp>

#include "engine/assembly/assembler_contract.hpp"
#include "util/simd_ops.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::assembly {

// One leaf: a record read and written whole through the Layout. Every
// Assembler tree bottoms out in these, and one can be a whole field:
// LeafAssembler<Lidar> holds one Lidar per row, which an Op takes as
// `const Lidar&`. With several records, segment k of the field's ordering
// holds Rs' k-th (SegmentedLayout). An arithmetic record also reads as a
// batch and accumulates; any other reads one instance at a time.
// Example: using Assembler = LeafAssembler<Encoder, Gyroscope, Lidar>;
template <typename... Rs>
  requires(
      sizeof...(Rs) > 0 && ((std::is_trivially_copyable_v<Rs> &&
                             std::is_default_constructible_v<Rs>) &&
                            ...)
  )
struct LeafAssembler {
  using Records = util::TypeList<Rs...>;  // one per segment
  using ScalarType = std::tuple_element_t<0, std::tuple<Rs...>>;  // the first
  static constexpr size_t kNumFields = 1;  // a record is one leaf

 private:
  // Whether it's one arithmetic record, which batches, zeroes and accumulates.
  static constexpr bool kScalar =
      sizeof...(Rs) == 1 && std::is_arithmetic_v<ScalarType>;

  // The record a read or write as TargetScalar touches: itself, or a batch's
  // own scalar.
  template <typename TargetScalar>
  using LeafOf = std::conditional_t<
      util::kIsOneOfV<TargetScalar, Rs...>,
      TargetScalar,
      ScalarType>;

 public:
  // What it reads one instance as: a record, or a batch of an arithmetic one.
  template <typename TargetScalar>
    requires(util::kIsOneOfV<TargetScalar, Rs...> ||
             (kScalar && std::same_as<TargetScalar, xsimd::batch<ScalarType>>))
  using Value = TargetScalar;

  // Reads one instance.
  //
  // TargetScalar: a record, or a batch of the arithmetic one.
  // Layout: the field's layout.
  // field0: the instance's address.
  // Returns: the record.
  // Example: auto lidar = Assembler::Read<Lidar, SegmentedLayout>(p, 0);
  template <typename TargetScalar, typename Layout>
  static Value<TargetScalar> Read(
      const std::byte* field0, size_t /*field_stride_bytes*/
  ) {
    return Layout::template LoadLeaf<TargetScalar, LeafOf<TargetScalar>>(field0
    );
  }

  // Reads one record into every lane of TargetScalar.
  //
  // TargetScalar: the record, or a batch of the arithmetic one.
  // Layout: the field's layout.
  // field0: the record's address.
  // Returns: it, broadcast.
  // Example: auto g = Assembler::Broadcast<Batch, PlanarLayout>(p, 0);
  template <typename TargetScalar, typename Layout>
  static Value<TargetScalar> Broadcast(
      const std::byte* field0, size_t /*field_stride_bytes*/
  ) {
    return Layout::template BroadcastLeaf<TargetScalar, LeafOf<TargetScalar>>(
        field0
    );
  }

  // Writes one instance.
  //
  // TargetScalar: a record, or a batch of the arithmetic one.
  // Layout: the field's layout.
  // field0: (out) the instance's address.
  // value: the record.
  // Example: Assembler::Write<Lidar, SegmentedLayout>(p, 0, lidar);
  template <typename TargetScalar, typename Layout>
  static void Write(
      std::byte* field0,
      size_t /*field_stride_bytes*/,
      const Value<TargetScalar>& value
  ) {
    Layout::template StoreLeaf<LeafOf<TargetScalar>>(field0, value);
  }

  // An arithmetic leaf's zero, what a reduced output starts from.
  //
  // TargetScalar: the scalar or its batch.
  // Returns: 0.
  // Example: auto zero = Assembler::Zero<Batch>();
  template <typename TargetScalar>
    requires kScalar
  static Value<TargetScalar> Zero() {
    return TargetScalar(0);
  }

  // Adds the sum of value's lanes named in `lanes` into an arithmetic leaf.
  //
  // TargetScalar: the scalar or its batch.
  // Layout: the field's layout.
  // field0: (out) the leaf's address.
  // value: what's added.
  // lanes: which lanes are summed, bit i for lane i.
  // Example: Assembler::Accumulate<Batch, PlanarLayout>(p, 0, partial);
  template <typename TargetScalar, typename Layout>
    requires kScalar
  static void Accumulate(
      std::byte* field0,
      size_t /*field_stride_bytes*/,
      const Value<TargetScalar>& value,
      std::uint64_t lanes = ~std::uint64_t{0}
  ) {
    Layout::template AccumulateLeaf<ScalarType>(field0, value, lanes);
  }

  // What a padding row holds when this leaf is a whole field: a
  // value-initialized record. Inside a tree, the tree's own target decides; a
  // segmented field's padding has no storage.
  //
  // Returns: ScalarType{}.
  // Example: Assembler::Write<R, Layout>(p, 0, Assembler::PaddingSeed());
  static ScalarType PaddingSeed() { return ScalarType{}; }
};

}  // namespace achilles::engine::assembly
