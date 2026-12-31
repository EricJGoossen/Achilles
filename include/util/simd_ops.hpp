// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Helpers that treat scalars and SIMD batches alike: masks, lane counts,
// reductions.

#pragma once

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <xsimd/xsimd.hpp>

namespace achilles::util {

// Whether any lane of a batch mask is set.
//
// T: an xsimd batch_bool.
// mask: the mask.
// Returns: true if any lane is true.
// Example: if (util::AnyTrue(a < b)) { ... }
template <typename T>
  requires(xsimd::is_batch_bool<T>::value)
inline bool AnyTrue(const T& mask) {
  return xsimd::any(mask);
}
// The scalar case of AnyTrue: the bool itself.
//
// T: a bool-like scalar.
// mask: the value.
// Returns: mask, as a bool.
// Example: util::AnyTrue(x < y);
template <typename T>
inline bool AnyTrue(const T& mask) {
  return mask;
}

// Whether every lane of a batch mask is set.
//
// T: an xsimd batch_bool.
// mask: the mask.
// Returns: true if every lane is true.
// Example: EXPECT_TRUE(util::AllTrue(v.IsApprox(expected)));
template <typename T>
  requires(xsimd::is_batch_bool<T>::value)
inline bool AllTrue(const T& mask) {
  return xsimd::all(mask);
}
// The scalar case of AllTrue: the bool itself.
//
// T: a bool-like scalar.
// mask: the value.
// Returns: mask, as a bool.
// Example: util::AllTrue(x < y);
template <typename T>
inline bool AllTrue(const T& mask) {
  return mask;
}

// Loads a whole batch from ptr[idx], aligned.
//
// T: the batch type to load.
// ElemT: the element type in memory.
// ptr: the start of the array.
// idx: the first element to load.
// Returns: the batch at ptr[idx].
// Requires: idx is a multiple of T's lane count.
// Example: auto x = util::SimdLoad<xsimd::batch<float>>(data, 8);
template <typename T, typename ElemT>
  requires(xsimd::is_batch<T>::value)
inline T SimdLoad(const ElemT* ptr, std::size_t idx) {
  assert(
      idx % T::size == 0 && "SIMD load index must be aligned to batch width"
  );
  return xsimd::load_aligned(ptr + idx);
}
// The scalar case of SimdLoad: one element.
//
// T: the scalar type to load.
// ElemT: the element type in memory.
// ptr: the start of the array.
// idx: the element to load.
// Returns: ptr[idx].
// Example: float x = util::SimdLoad<float>(data, 3);
template <typename T, typename ElemT>
inline T SimdLoad(const ElemT* ptr, std::size_t idx) {
  return ptr[idx];
}

// Loads the one element at ptr[0] into every lane of a batch. Reads only one
// element, so it needs no alignment.
//
// T: the batch type to fill.
// ElemT: the element type in memory.
// ptr: the element.
// Returns: a batch with *ptr in every lane.
// Example: auto g = util::SimdBroadcast<xsimd::batch<float>>(&gravity);
template <typename T, typename ElemT>
  requires(xsimd::is_batch<T>::value)
inline T SimdBroadcast(const ElemT* ptr) {
  return xsimd::broadcast(*ptr);
}
// The scalar case of SimdBroadcast: ptr[0] itself.
//
// T: the scalar type to load.
// ElemT: the element type in memory.
// ptr: the element.
// Returns: *ptr.
// Example: float g = util::SimdBroadcast<float>(&gravity);
template <typename T, typename ElemT>
inline T SimdBroadcast(const ElemT* ptr) {
  return *ptr;
}

// Stores a whole batch at ptr[idx], aligned.
//
// T: the batch type to store.
// ElemT: the element type in memory.
// ptr: the start of the array.
// idx: the first element to write.
// val: the batch to store.
// Requires: idx is a multiple of T's lane count.
// Example: util::SimdStore(data, 8, x);
template <typename T, typename ElemT>
  requires(xsimd::is_batch<T>::value)
inline void SimdStore(ElemT* ptr, std::size_t idx, T val) {
  assert(
      idx % T::size == 0 && "SIMD store index must be aligned to batch width"
  );
  xsimd::store_aligned(ptr + idx, val);
}
// The scalar case of SimdStore: one element.
//
// T: the scalar type to store.
// ElemT: the element type in memory.
// ptr: the start of the array.
// idx: the element to write.
// val: the value to store.
// Example: util::SimdStore(data, 3, 1.0F);
template <typename T, typename ElemT>
inline void SimdStore(ElemT* ptr, std::size_t idx, T val) {
  ptr[idx] = val;
}

// Adds the sum of val's lanes named in `lanes` onto ptr[0]: a batch folded
// into one element.
//
// T: the batch type.
// ElemT: the element type in memory.
// ptr: (out) the element accumulated into.
// val: the batch to add.
// lanes: which lanes to fold in, bit i for lane i; the rest add nothing.
// Example: util::SimdAccumulate(&total, contributions);
template <typename T, typename ElemT>
  requires(xsimd::is_batch<T>::value)
inline void SimdAccumulate(
    ElemT* ptr, T val, std::uint64_t lanes = ~std::uint64_t{0}
) {
  constexpr std::uint64_t kAll = (std::uint64_t{1} << T::size) - 1;
  if ((lanes & kAll) != kAll) {
    using Bool = typename T::batch_bool_type;
    val = xsimd::select(
        Bool::from_mask(lanes & kAll), val, T(typename T::value_type{0})
    );
  }
  *ptr += xsimd::reduce_add(val);
}
// The scalar case of SimdAccumulate: ptr[0] += val, if lane 0 is named.
//
// T: the scalar type.
// ElemT: the element type in memory.
// ptr: (out) the element accumulated into.
// val: the value to add.
// lanes: whether to add it, in bit 0.
// Example: util::SimdAccumulate(&total, 1.0F);
template <typename T, typename ElemT>
inline void SimdAccumulate(
    ElemT* ptr, T val, std::uint64_t lanes = ~std::uint64_t{0}
) {
  if ((lanes & 1U) != 0) {
    *ptr += val;
  }
}

// T, or an xsimd batch of it when IsBatch: a type chosen by whether code runs
// batched.
template <bool IsBatch, typename T>
using SimdT = std::conditional_t<IsBatch, xsimd::batch<T>, T>;

// Picks if_true or if_false per lane. A mask whose lane type differs from T's
// (an integer activation mask choosing between floats) is reinterpreted into
// T's element type first.
//
// MaskT: an xsimd batch_bool, of any element type.
// T: the batch type chosen between.
// mask: which lanes take if_true.
// if_true: the value where the mask is set.
// if_false: the value where it isn't.
// Returns: the per-lane choice.
// Example: auto clamped = util::Select(x < lo, lo, x);
template <typename MaskT, typename T>
  requires(xsimd::is_batch_bool<MaskT>::value && xsimd::is_batch<T>::value)
inline T Select(const MaskT& mask, T if_true, T if_false) {
  using ElemT = typename T::value_type;
  using MaskElemT = typename MaskT::value_type;
  if constexpr (std::is_same_v<MaskElemT, ElemT>) {
    return xsimd::select(mask, if_true, if_false);
  } else {
    auto elem_mask = xsimd::bitwise_cast<ElemT>(xsimd::bitwise_cast(mask)) !=
                     T{static_cast<ElemT>(0)};
    return xsimd::select(elem_mask, if_true, if_false);
  }
}
// The scalar case of Select: a plain choice.
//
// MaskT: a bool-like scalar.
// T: the type chosen between.
// mask: whether to take if_true.
// if_true: the value when the mask is set.
// if_false: the value when it isn't.
// Returns: the chosen value.
// Example: float y = util::Select(x < 0.0F, 0.0F, x);
template <typename MaskT, typename T>
inline T Select(const MaskT& mask, T if_true, T if_false) {
  return mask ? if_true : if_false;
}

// The sign of `v` per lane, by select rather than branch.
//
// T: a scalar or batch.
// v: the value.
// Returns: +1 where v >= 0, -1 elsewhere.
// Example: auto s = util::Sign(velocity);
template <typename T>
inline T Sign(T v) {
  return Select(v >= T(0), T(1), T(-1));
}

// Whether T is an xsimd batch: false here, true for the specialization below.
template <typename T>
struct IsXsimdBatch : std::false_type {};

// Any xsimd batch, of any element type and architecture.
template <typename T, typename Arch>
struct IsXsimdBatch<xsimd::batch<T, Arch>> : std::true_type {};

// Whether T is an xsimd batch.
template <typename T>
inline constexpr bool kIsXsimdBatch = IsXsimdBatch<T>::value;

// How many scalars T packs: 1 for a plain arithmetic T, its lane count for a
// batch. Lets code that indexes by elements stay the same either way.
//
// T: a scalar or batch.
// Returns: T's lane count.
// Example: constexpr std::size_t kStride = util::LaneCountOf<Batch>();
template <typename T>
constexpr std::size_t LaneCountOf() {
  if constexpr (kIsXsimdBatch<T>) {
    return T::size;
  } else {
    return 1;
  }
}

// Guarantees T is a scalar the math types work with: a plain arithmetic type,
// or an xsimd batch of one. Every Matrix, Vector, Quaternion, Dual and Inertia
// is templated on such a T.
template <typename T>
concept ArithmeticLike =
    std::is_arithmetic_v<T> ||
    (kIsXsimdBatch<T> && std::is_arithmetic_v<typename T::value_type>);

// The integer element with ScalarOrBatch's own element width: std::int32_t for
// a 4-byte element, std::int64_t for an 8-byte one. A batch's lane count
// follows its element width, so a mask element of any other width would have a
// different lane count from the type it travels with.
// Example: using Mask = MaskElementFor<float>::Type;  // std::int32_t
template <typename ScalarOrBatch, bool IsBatch = kIsXsimdBatch<ScalarOrBatch>>
struct MaskElementFor {
  using Type = std::
      conditional_t<sizeof(ScalarOrBatch) >= 8, std::int64_t, std::int32_t>;
};
// The batch case of MaskElementFor: sized by the batch's element.
// Example: using Mask = MaskElementFor<xsimd::batch<double>>::Type;  // int64
template <typename ScalarOrBatch>
struct MaskElementFor<ScalarOrBatch, true> {
  using Type = std::conditional_t<
      sizeof(typename ScalarOrBatch::value_type) >= 8,
      std::int64_t,
      std::int32_t>;
};

// Integer storage with ScalarOrBatch's exact lane count: MaskElementFor's
// integer for a scalar, a batch of it for a batch. Lets a bitmask type (such as
// ActivationMask) follow another type's scalar-or-batch shape.
template <typename ScalarOrBatch>
using MaskStorageFor = std::conditional_t<
    kIsXsimdBatch<ScalarOrBatch>,
    xsimd::batch<typename MaskElementFor<ScalarOrBatch>::Type>,
    typename MaskElementFor<ScalarOrBatch>::Type>;

// Guarantees StorageT is integer storage for bitwise work: a plain integer, or
// an xsimd batch of one. Narrower than ArithmeticLike.
template <typename StorageT>
concept StorageLike = std::is_integral_v<StorageT> ||
                      (kIsXsimdBatch<StorageT> &&
                       std::is_integral_v<typename StorageT::value_type>);

// The lane type of a StorageLike T: T itself for a scalar.
// Example: constexpr int kBits = sizeof(StorageLane<T>::Type) * 8;
template <typename T>
struct StorageLane {
  using Type = T;
};

// The batch case of StorageLane: the batch's element type.
template <typename T>
  requires kIsXsimdBatch<T>
struct StorageLane<T> {
  using Type = typename T::value_type;
};

// The lane type of a StorageLike T (StorageLane).
template <typename T>
using StorageLaneT = typename StorageLane<T>::Type;

}  // namespace achilles::util