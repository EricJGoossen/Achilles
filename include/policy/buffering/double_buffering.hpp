// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Two halves, swapped by flipping their group's parity.

#pragma once

#include <bit>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "policy/buffering/base_buffering.hpp"
#include "util/tmp.hpp"

namespace achilles::policy::buffering {

// Two halves, swapped by flipping Group's parity. Both sides name the same
// SharedAs slot, so they share one block; Side only picks which half a View
// addresses: the reader half `parity`, the writer the other. Nothing resets on
// a swap: the write half keeps what it last held.
// Example: using Buffering = DoubleBuffering<TorqueSlot, BufferSide::kRead>;
template <typename Group, BufferSide Side>
struct DoubleBuffering {
  using BufferGroup = Group;                     // whose parity it reads
  static constexpr std::size_t kBlockCount = 2;  // two halves
  // Both sides are one storage, for SharedAs's shape check.
  using Storage = DoubleBuffering<Group, BufferSide::kRead>;

  // Where this side's half starts.
  //
  // parity: the group's parity.
  // block_bytes: one half's bytes.
  // Returns: the half's offset, in bytes.
  // Requires: a parity.
  // Example: std::size_t offset = Buffering::ReadOffset(parity, bytes);
  static std::size_t ReadOffset(
      const BufferParity* parity, std::size_t block_bytes
  ) {
    assert(
        parity != nullptr &&
        "DoubleBuffering: a View over a double-buffered field needs its "
        "group's parity."
    );
    return Side == BufferSide::kRead ? parity->value * block_bytes
                                     : WriteHalfOffset(parity, block_bytes);
  }

  // Copies the populated first half into the second: run once, after
  // SimAllocator seeds and populates the first.
  //
  // region: (out) the field's two halves.
  // block_bytes: one half's bytes.
  // Example: Buffering::Replicate(region, bytes);
  static void Replicate(std::byte* region, std::size_t block_bytes) {
    std::memcpy(region + block_bytes, region, block_bytes);
  }
};

static_assert(BufferingPolicyLike<DoubleBuffering<void, BufferSide::kRead>>);

}  // namespace achilles::policy::buffering
