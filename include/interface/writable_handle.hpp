// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The one write interface shared by writable state handles and actuator
// handles.

#pragma once

namespace achilles::interface {

// Guarantees H can be written from outside the sim: it names what it's written
// with, Written, and takes one in Write(), which waits in the sim for the next
// Step(). Writable state handles (a joint's value) and actuator handles (a
// command) are; read-only state handles and sensor handles aren't.
template <typename H>
concept WritableHandleLike = requires {
  typename H::Written;
} && requires(const H& handle, const typename H::Written& value) {
  handle.Write(value);
};

}  // namespace achilles::interface
