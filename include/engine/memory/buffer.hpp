// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// An aligned, owning byte buffer.

#pragma once

#include <cstddef>

namespace achilles::engine::memory {

// An aligned, owning byte buffer (move-only). Alignment is always given: a
// SIMD block needs alignof(xsimd::batch<T>), more than plain new guarantees,
// hence aligned operator new rather than unique_ptr<std::byte[]>, whose
// deleter can't carry the alignment.
// Example: Buffer storage(bytes, 64);
class Buffer {
 public:
  Buffer() = default;

  // A buffer of `bytes` at `alignment`. Zero bytes is allowed: Data() is still
  // a distinct non-null pointer, matching an arena hosting nothing.
  //
  // bytes: its size.
  // alignment: its alignment.
  // Requires: alignment a power of two.
  // Example: Buffer storage(1024, 32);
  Buffer(std::size_t bytes, std::size_t alignment);

  Buffer(const Buffer&) = delete;
  Buffer& operator=(const Buffer&) = delete;

  Buffer(Buffer&& other) noexcept;
  Buffer& operator=(Buffer&& other) noexcept;

  ~Buffer();

  std::byte* Data() const { return data_; }
  std::size_t Bytes() const { return bytes_; }
  std::size_t Alignment() const { return alignment_; }
  bool IsValid() const { return data_ != nullptr; }

  // Whether Data() satisfies `alignment`: what Arena asserts when carving, so a
  // misaligned SIMD load fails with a named cause.
  //
  // alignment: the alignment to check.
  // Returns: whether Data() is a multiple of it.
  // Example: assert(buffer.IsAlignedTo(alignment));
  bool IsAlignedTo(std::size_t alignment) const;

 private:
  // Frees the storage, if any, and empties the buffer.
  //
  // Example: Release();
  void Release();

  // Asserts `alignment` is a power of two before operator new sees it: called
  // from the data_ initializer, since a constructor body runs too late and a
  // bad align_val_t is undefined behavior.
  //
  // alignment: the requested alignment.
  // Returns: alignment, unchanged.
  // Requires: a power of two.
  // Example: data_(Allocate(bytes, CheckedAlignment(alignment)))
  static std::size_t CheckedAlignment(std::size_t alignment);

  std::byte* data_ = nullptr;  // its storage, or null
  std::size_t bytes_ = 0;      // its size
  std::size_t alignment_ = 0;  // its alignment
};

}  // namespace achilles::engine::memory
