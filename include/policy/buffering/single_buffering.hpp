// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One block, read in place: every field's default.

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

// One block, read in place: the default for every field.
// Example: using Buffering = SingleBuffering;
struct SingleBuffering {
  static constexpr std::size_t kBlockCount = 1;  // one block

  // Where reads start: always the block's start.
  //
  // Returns: 0.
  // Example: SingleBuffering::ReadOffset(nullptr, bytes);
  static constexpr std::size_t ReadOffset(
      const BufferParity* /*parity*/, std::size_t /*block_bytes*/
  ) {
    return 0;
  }

  // Nothing to copy: one block.
  static void Replicate(std::byte* /*region*/, std::size_t /*block_bytes*/) {}
};

static_assert(BufferingPolicyLike<SingleBuffering>);

}  // namespace achilles::policy::buffering
