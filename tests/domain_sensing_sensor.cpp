// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::sensing::Sensor, every sensor kind's base: Update runs the
// kind's Read when due, and Scan its Observe, each with the tick it's due at.
#include <gtest/gtest.h>

#include "domain/attachment/attachment.hpp"
#include "domain/clock/sim_clock.hpp"
#include "domain/sensing/sensor.hpp"

using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::attachment::AttachmentTick;
using achilles::domain::attachment::Reading;
using achilles::domain::attachment::SimInputs;
using achilles::domain::clock::SimClock;
using achilles::domain::sensing::Sensor;

namespace {

// The smallest kind: reads its count of Reads, and counts Observes.
struct Counted {
  int observed = 0;  // Observe calls
};
class CountingSensor
    : public Sensor<CountingSensor, SimInputs<>, Counted, int> {
 public:
  using Sensor::Sensor;
  void Read(const AttachmentTick& tick, Counted* state, int* out) const {
    *out = state->observed * 100 + static_cast<int>(tick.tick);
  }
  void Observe(const AttachmentTick& /*tick*/, int body, Counted* state) const {
    state->observed += body;
  }
};

}  // namespace

// A due Update reads into the output and stamps it with the clock's tick.
TEST(SensorUpdate, ReadsWhenDue) {
  const CountingSensor sensor(AttachmentOptions{});
  Counted state{.observed = 2};
  Reading<int> out;
  sensor.Update(
      SimClock{.time = 0.0, .tick = 5}, 0.01F, Reading<int>{}, &state, &out
  );
  EXPECT_EQ(out.value, 205);
  EXPECT_EQ(out.sequence, 1U);
}

// Scan observes only when a sample is due: a scanning kind gathers the scene
// once per sample, not every tick.
TEST(SensorScan, ObservesOnlyWhenDue) {
  const CountingSensor sensor(AttachmentOptions{.period = 1.0F});
  Counted state;
  sensor.Scan(SimClock{}, 0.01F, Reading<int>{}, &state, 3);
  EXPECT_EQ(state.observed, 3);
  const Reading<int> last{.value = 0, .sample_time = 0.0, .sequence = 1};
  sensor.Scan(SimClock{.time = 0.5, .tick = 50}, 0.01F, last, &state, 3);
  EXPECT_EQ(state.observed, 3);
}

// Every sensor is declared under "sensor:" and takes no command.
TEST(Sensor, IsDeclaredAsASensor) { EXPECT_EQ(CountingSensor::kKey, "sensor"); }
