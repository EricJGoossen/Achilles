// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A handle to one scalar of a double-buffered field's write half.

#pragma once

#include <bit>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "policy/buffering/base_buffering.hpp"
#include "util/tmp.hpp"

namespace achilles::engine::memory {

// A handle to one scalar of a double-buffered field's write half: whichever
// half the read side isn't on this tick. Holds only pointers into the arena,
// so it's cheap to copy and valid as long as the arena.
// Example: view.WriteSlot(row, leaf).Add(effort);
template <typename ScalarT>
class BufferedScalar {
 public:
  // A handle to one scalar.
  //
  // first_element: its address in the first half.
  // block_bytes: one half's bytes.
  // parity: its group's parity.
  // Example: BufferedScalar<float> slot(element, block_bytes, parity);
  BufferedScalar(
      std::byte* first_element,
      std::size_t block_bytes,
      const policy::buffering::BufferParity* parity
  )
      : first_element_(first_element),
        block_bytes_(block_bytes),
        parity_(parity) {}

  // Adds onto the next swap's value.
  //
  // value: what's added.
  // Example: slot.Add(effort);
  void Add(ScalarT value) const { *Address() += value; }

 private:
  // Where the scalar is in the write half right now.
  //
  // Returns: its address.
  // Example: *Address() += value;
  ScalarT* Address() const {
    return std::bit_cast<ScalarT*>(
        first_element_ +
        policy::buffering::WriteHalfOffset(parity_, block_bytes_)
    );
  }

  std::byte* first_element_;  // its address in the first half
  std::size_t block_bytes_;   // one half's bytes
  const policy::buffering::BufferParity* parity_;  // its group's parity
};

}  // namespace achilles::engine::memory
