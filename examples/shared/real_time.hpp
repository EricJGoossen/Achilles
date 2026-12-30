// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The real-time loop the example programs share, with their displays.

#pragma once

#include <algorithm>
#include <chrono>
#include <exception>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

#include "achilles/build_config.hpp"
#include "display/renderer.hpp"

namespace achilles::examples {

// Runs an example in real time: each pass, as many fixed-dt ticks as the wall
// clock covers, clamped so a hitch isn't a burst, until a tick returns false
// or done(). With the display, each pass also draws one frame of the windows
// attach() opens, and closing them all stops it; with none, it runs
// window-less.
//
// WithDisplay: whether to open windows; a parameter, so a build without the
// display never names it.
// AttachFn: attach's type.
// TickFn: tick's type.
// DoneFn: done's type.
// title: the windows' title.
// dt: the tick's length, in s.
// attach: opens the windows on a display::Renderer&.
// tick: one tick; returns false to stop.
// done: whether the run is over.
// Example: RunInRealTime("maze", kDt, attach, tick, [&] { return finished; });
template <
    bool WithDisplay = kWithDisplay,
    typename AttachFn,
    typename TickFn,
    typename DoneFn>
void RunInRealTime(
    std::string_view title,
    float dt,
    const AttachFn& attach,
    const TickFn& tick,
    const DoneFn& done
) {
  using Renderer = display::Renderer;
  [[maybe_unused]] std::
      conditional_t<WithDisplay, std::optional<Renderer>, bool> renderer{};
  if constexpr (WithDisplay) {
    try {
      renderer.emplace(title);
      attach(*renderer);
    } catch (const std::exception& e) {
      std::cerr << title << ": no display (" << e.what()
                << ") -- running without one.\n";
      renderer.reset();
    }
  }

  constexpr float kMaxFrameTime = 0.25F;  // s of wall time one pass covers
  float accumulator = 0.0F;
  auto last_time = std::chrono::steady_clock::now();
  bool running = true;
  while (running && !done()) {
    const auto now = std::chrono::steady_clock::now();
    accumulator += std::min(
        std::chrono::duration<float>(now - last_time).count(), kMaxFrameTime
    );
    last_time = now;
    while (running && accumulator >= dt) {
      if constexpr (WithDisplay) {
        if (renderer.has_value()) {
          renderer->ApplyWrites();
        }
      }
      running = tick();
      accumulator -= dt;
    }
    if constexpr (WithDisplay) {
      if (running && renderer.has_value()) {
        running = renderer->Draw();
      }
    }
  }
}

}  // namespace achilles::examples
