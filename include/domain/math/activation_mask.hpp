// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#pragma once

#include <array>
#include <cstddef>
#include <tuple>
#include <type_traits>
#include <xsimd/xsimd.hpp>

#include "engine/assembler.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::math {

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
  constexpr explicit ActivationMask(StorageT m) : m_(m & kValidMask) {}
  constexpr explicit ActivationMask(std::array<bool, N> values) : m_(0) {
    for (std::size_t i = 0; i < N; i++) {
      m_ |= static_cast<StorageT>(values[i]) << i;
    }
  }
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
  constexpr BatchMask AllTrue() const { return m_ == kValidMask; }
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
  constexpr ActivationMask operator~() const {
    return ActivationMask(~m_ & kValidMask);
  }
  constexpr ActivationMask& NegateInPlace() {
    m_ = ~m_ & kValidMask;
    return *this;
  }

 private:
  StorageT m_;
};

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

// ActivationMask<StorageT, N> takes two template parameters, but
// Assembler's Target needs a single-scalar-parameter template -- this
// curries N so each width has its own Assembler.
template <std::size_t N>
struct ActivationMaskFor {
  template <typename StorageT>
  using Target = ActivationMask<StorageT, N>;
};

// `PairedT` is the plain scalar (e.g. algorithms::ScalarOperationT, never a
// batch -- see e.g. spatial::TransformAssembler<ScalarOperationT>'s own
// pairing convention) this mask field travels alongside in the same
// Algorithm; its own storage picks a same-width integer (via
// util::MaskStorageFor) so this field's real batch lane count always
// matches every other field's, rather than defaulting to a fixed int32
// that only happens to match a float-paired sim (see util::MaskElementFor's
// own comment on why a width mismatch here silently splits one batch group
// into two).
template <std::size_t N, typename PairedT = std::int32_t>
using ActivationMaskAssembler = engine::Assembler<
    ActivationMaskFor<N>::template Target,
    util::MaskStorageFor<PairedT>,
    engine::RepeatTypes<1>>;
static_assert(engine::BatchAssemblerLike<ActivationMaskAssembler<8>>);

}  // namespace achilles::domain::math
