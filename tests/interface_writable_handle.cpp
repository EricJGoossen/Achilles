// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetype for interface/writable_handle.hpp, checked against
// its concept. Compile-time only; the real handles' own checks are in
// interface_attachment_handle.cpp and interface_state_handle.cpp.
#include "interface/writable_handle.hpp"

using achilles::interface::WritableHandleLike;

namespace {

// Exactly what WritableHandleLike requires: what it's written with, and a
// const Write taking one.
struct WritableHandleArchetype {
  using Written = float;
  void Write(const Written& /*value*/) const {}
};
static_assert(WritableHandleLike<WritableHandleArchetype>);

// A handle that only reads isn't one.
struct ReadOnlyHandle {
  using Written = float;
};
static_assert(!WritableHandleLike<ReadOnlyHandle>);

}  // namespace
