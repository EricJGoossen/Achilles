// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The one fixed, bump-allocated block.

#pragma once

#include <cstddef>

#include "engine/memory/buffer.hpp"

namespace achilles::engine::memory {

// The sim's whole fixed backing store: one over-aligned Buffer, bump-allocated,
// with no per-block free and no growth. Every field block is carved from here
// when SimAllocator builds the sim and lives until it dies; resizing the sim
// means building a new one.
// Example: Arena arena(bytes, alignof(xsimd::batch<float>));
class Arena {
 public:
  // An arena of `total_bytes`, as SimAllocator's measure pass computed.
  //
  // total_bytes: everything that will be carved.
  // base_alignment: the largest alignment any block needs.
  // Requires: base_alignment a power of two.
  // Example: Arena arena(measured, alignment);
  Arena(std::size_t total_bytes, std::size_t base_alignment);

  // Access
  std::size_t Used() const { return cursor_; }
  std::size_t Capacity() const { return buffer_.Bytes(); }
  std::size_t BaseAlignment() const { return buffer_.Alignment(); }
  bool IsValid() const { return buffer_.IsValid(); }

  // Carves the next block: rounds the cursor up to `alignment`, then bumps it
  // by `bytes`. Overflow is a bug in SimAllocator's exact measure pass, so it
  // asserts.
  //
  // bytes: the block's size.
  // alignment: its alignment.
  // Returns: the block.
  // Requires: alignment <= BaseAlignment(), and room left.
  // Example: std::byte* block = arena.Allocate(bytes, Layout::Alignment<A>());
  std::byte* Allocate(std::size_t bytes, std::size_t alignment);

  // Zero-fills a just-carved block, so an unwritten row reads zero rather than
  // stale memory. Zero isn't safe for every field (a zero Quaternion is
  // degenerate): SimAllocator's padding-seed pass writes each type's own
  // PaddingSeed afterwards.
  //
  // block: (out) the block.
  // bytes: its size.
  // Example: arena.ZeroFill(block, bytes);
  void ZeroFill(std::byte* block, std::size_t bytes);

 private:
  Buffer buffer_;           // its storage
  std::size_t cursor_ = 0;  // bytes carved so far
};

}  // namespace achilles::engine::memory
