// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Per-lane bit masks.

#pragma once

#include <array>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <xsimd/xsimd.hpp>

#include "util/simd_ops.hpp"

namespace achilles::domain::math {

// N bits in one StorageT, per lane: which of a joint's N subspace columns are
// active, for one row or a batch of rows. Bits past N are always zero.
// Example: ActivationMask<std::int32_t, 3> mask(true, false, true);
template <util::StorageLike StorageT, std::size_t N>
  requires(N > 0 && N <= sizeof(util::StorageLaneT<StorageT>) * 8)
class ActivationMask {
  using BatchMask = std::conditional_t<
      util::kIsXsimdBatch<StorageT>,
      xsimd::batch_bool<util::StorageLaneT<StorageT>>,
      bool>;
  using Lane = util::StorageLaneT<StorageT>;
  using LaneBits = std::make_unsigned_t<Lane>;
  static constexpr std::size_t kLaneBits = sizeof(Lane) * 8;
  // Built in the lane's own unsigned type: a plain `(1 << N) - 1` shifts an
  // int, which is undefined once N reaches 32 (a full-width int32 mask, e.g.
  // a 32-wide GPU warp) and wrong for any N past 31 on wider lanes.
  static constexpr Lane kValidMask = static_cast<Lane>(
      N == kLaneBits ? LaneBits(~LaneBits{0}) : LaneBits((LaneBits{1} << N) - 1)
  );

 public:
  using ScalarType = StorageT;

  // Constructors
  constexpr ActivationMask() : m_() {}
  // Takes the bits of `m`, dropping any past N.
  //
  // m: the bits, bit i for column i.
  // Example: ActivationMask<std::int32_t, 6> mask(0b101);
  constexpr explicit ActivationMask(StorageT m) : m_(m & kValidMask) {}
  // Sets bit i where values[i] is true.
  //
  // values: one per bit.
  // Example: ActivationMask<std::int32_t, 2> mask(std::array{true, false});
  constexpr explicit ActivationMask(std::array<bool, N> values) : m_(0) {
    for (std::size_t i = 0; i < N; i++) {
      m_ |= static_cast<StorageT>(values[i]) << i;
    }
  }
  // Sets bit i where the i-th argument is true.
  //
  // Bools: N types convertible to bool.
  // values: one per bit.
  // Example: ActivationMask<std::int32_t, 3> mask(true, false, true);
  template <typename... Bools>
    requires(sizeof...(Bools) == N && (std::convertible_to<Bools, bool> && ...))
  constexpr explicit ActivationMask(Bools... values) : m_(0) {
    std::array<bool, N> values_array = {static_cast<bool>(values)...};

    for (std::size_t i = 0; i < N; i++) {
      m_ |= static_cast<StorageT>(values_array[i]) << i;
    }
  }

  // Static constructors
  static constexpr ActivationMask Zero() { return {}; }
  constexpr ActivationMask& SetZero() {
    m_ = 0;
    return *this;
  }
  static constexpr ActivationMask Ones() {
    return ActivationMask(StorageT(kValidMask));
  }
  constexpr ActivationMask& SetOnes() {
    m_ = kValidMask;
    return *this;
  }
  static constexpr ActivationMask PaddingSeed() { return Zero(); }

  // Access
  constexpr std::tuple<StorageT> ToTuple() const { return std::make_tuple(m_); }
  // Whether bit i is set, per lane.
  //
  // i: the bit.
  // Returns: a mask, set in lanes where bit i is.
  // Example: if (util::AnyTrue(mask[2])) { ... }
  constexpr BatchMask operator[](std::size_t i) const {
    return (m_ & static_cast<Lane>(Lane{1} << i)) != 0;
  }
  constexpr StorageT AsStorage() const { return m_; }
  static constexpr std::size_t Size() { return N; }
  constexpr bool IsBatched() const { return util::kIsXsimdBatch<StorageT>; }

  // Comparison
  friend constexpr BatchMask operator==(
      const ActivationMask& a, const ActivationMask& b
  ) {
    return (a.m_ == b.m_);
  }
  friend constexpr BatchMask operator!=(
      const ActivationMask& a, const ActivationMask& b
  ) {
    return !(a == b);
  }
  // Whether all N bits are set, per lane.
  //
  // Returns: a mask, set in lanes with every bit set.
  // Example: bool full = util::AllTrue(mask.AllTrue());
  constexpr BatchMask AllTrue() const { return m_ == kValidMask; }
  // Whether no bit is set, per lane.
  //
  // Returns: a mask, set in lanes with no bit set.
  // Example: bool welded = util::AllTrue(mask.AllFalse());
  constexpr BatchMask AllFalse() const { return m_ == 0; }

  // Elementwise Operations
  constexpr ActivationMask operator&(const ActivationMask& other) const {
    return ActivationMask(m_ & other.m_);
  }
  constexpr ActivationMask& operator&=(const ActivationMask& other) {
    m_ &= other.m_;
    return *this;
  }
  constexpr ActivationMask operator|(const ActivationMask& other) const {
    return ActivationMask(m_ | other.m_);
  }
  constexpr ActivationMask& operator|=(const ActivationMask& other) {
    m_ |= other.m_;
    return *this;
  }
  constexpr ActivationMask operator^(const ActivationMask& other) const {
    return ActivationMask(m_ ^ other.m_);
  }
  constexpr ActivationMask& operator^=(const ActivationMask& other) {
    m_ ^= other.m_;
    return *this;
  }
  // The complement, within the N bits.
  //
  // Returns: every bit of the N flipped.
  // Example: auto inactive = ~mask;
  constexpr ActivationMask operator~() const {
    return ActivationMask(~m_ & kValidMask);
  }
  // Flips every bit of the N, in place.
  //
  // Returns: this mask.
  // Example: mask.NegateInPlace();
  constexpr ActivationMask& NegateInPlace() {
    m_ = ~m_ & kValidMask;
    return *this;
  }

 private:
  StorageT m_;  // bit i for column i; bits past N zero
};

// Guarantees T is a fixed-width bit mask: named Zero and Ones, per-bit access,
// a compile-time Size(), comparisons, and the bitwise operators. What
// Matrix's masked row and column operations take.
template <typename T>
concept MaskLike = requires(T a, T ca, const T& other, std::size_t i) {
  // Static constructors
  { T::Zero() } -> std::same_as<T>;
  { T::Ones() } -> std::same_as<T>;

  // Mutating operations
  { a.SetZero() } -> std::same_as<T&>;
  { a.SetOnes() } -> std::same_as<T&>;
  { a.NegateInPlace() } -> std::same_as<T&>;

  // Access
  { ca[i] };
  { ca.AsStorage() };
  { T::Size() } -> std::same_as<std::size_t>;
  typename std::integral_constant<std::size_t, T::Size()>;

  // Comparison
  { ca == other };
  { ca != other };
  { ca.AllTrue() };
  { ca.AllFalse() };

  // Bitwise operations
  { ca& other } -> std::same_as<T>;
  { a &= other } -> std::same_as<T&>;
  { ca | other } -> std::same_as<T>;
  { a |= other } -> std::same_as<T&>;
  { ca ^ other } -> std::same_as<T>;
  { a ^= other } -> std::same_as<T&>;
  { ~ca } -> std::same_as<T>;
};
static_assert(MaskLike<ActivationMask<std::int32_t, 8>>);

// ActivationMask at width N, as a template on the storage alone: an Assembler's
// target must take one scalar parameter, so this curries N.
// Example: using Assembler = Assembler<ActivationMaskFor<1>::Target, T>;
template <std::size_t N>
struct ActivationMaskFor {
  template <typename StorageT>
  using Target = ActivationMask<StorageT, N>;
};

}  // namespace achilles::domain::math
