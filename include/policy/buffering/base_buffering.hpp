// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The base every buffering policy derives from, its concepts, and the
// parity a buffer group shares.
// Doc: docs/code/policy_buffering_base_buffering.md

#pragma once

#include <bit>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "util/tmp.hpp"

namespace achilles::policy::buffering {

// Which half of a group's buffer its read side addresses, 0 or 1: carved once
// per group in the arena (context::BufferParitySlot), so every View and
// BufferedScalar pointing at it sees the same flip, however many copies exist.
// Example: sim_state.FlipParity<ToyCommandGroup>();
struct BufferParity {
  std::uint32_t value = 0;  // the read half: 0 or 1
};

// Which half of a group's buffer a field sees (DoubleBuffering).
enum class BufferSide : std::uint8_t {
  kWrite,  // the half Ops accumulate into
  kRead,   // the half the tick reads
};

// Detects a buffering policy that belongs to a group (DoubleBuffering), and so
// reads that group's parity.
template <typename P>
concept GroupBufferedLike = requires { typename P::BufferGroup; };

namespace detail {
// A policy's declared Storage, for BufferStorageT to detect.
template <typename P>
using DeclaredStorage = typename P::Storage;
}  // namespace detail

// A buffering policy's storage identity -- what two fields sharing a block
// must agree on: the policy itself unless it declares a Storage.
template <typename P>
using BufferStorageT = util::DetectedOrT<P, detail::DeclaredStorage, P>;

// Guarantees P is a buffering policy: how many blocks a field keeps, where its
// read side starts given a parity, and how to copy the populated first block
// into the rest.
template <typename P>
concept BufferingPolicyLike =
    requires(std::byte* region, const BufferParity* parity, std::size_t n) {
      { P::kBlockCount } -> std::convertible_to<std::size_t>;
      { P::ReadOffset(parity, n) } -> std::convertible_to<std::size_t>;
      P::Replicate(region, n);
    };

// Where a group's write side starts: always the half its read side isn't on.
//
// parity: the group's parity.
// block_bytes: one half's bytes.
// Returns: the write half's offset, in bytes.
// Example: std::byte* write = base + WriteHalfOffset(parity, bytes);
inline std::size_t WriteHalfOffset(
    const BufferParity* parity, std::size_t block_bytes
) {
  return (parity->value ^ 1U) * block_bytes;
}

}  // namespace achilles::policy::buffering
