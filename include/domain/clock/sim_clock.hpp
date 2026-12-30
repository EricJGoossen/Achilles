// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The sim's one clock: time reached and ticks taken.

#pragma once

#include <cstdint>

namespace achilles::domain::clock {

// The sim's one clock: how much time the state has reached, and how many ticks
// it took. Lives in the sim's own memory, one for the whole sim, and is
// advanced at the end of every tick -- so during a tick it reads that tick's
// starting state's time, and between ticks the time the state has reached.
// Kept in double so a long run at a fine dt doesn't lose ticks to rounding (the
// physics itself runs in float).
// Example: SimClock clock; Advance(&clock, 0.002F);
struct SimClock {
  double time = 0.0;       // s since Init
  std::uint64_t tick = 0;  // ticks since Init
};

// Records that one tick of `dt` has passed.
//
// clock: (out) the clock to advance.
// dt: the tick's length, in s.
// Example: Advance(&clock, dt);
inline void Advance(SimClock* clock, float dt) {
  clock->time += static_cast<double>(dt);
  ++clock->tick;
}

}  // namespace achilles::domain::clock
