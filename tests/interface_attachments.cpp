// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Every attachment of a loaded scene, listed by kind through
// Simulation::Attachments: each once, with its name, instance and joint, and
// with the same handle Sensor() or Actuator() finds.
#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "domain/attachment/attachment.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "interface/attachments.hpp"
#include "interface/simulation.hpp"
#include "support/arms_scene.hpp"
#include "support/sensing_scene.hpp"
#include "support/temp_dir.hpp"

using achilles::domain::attachment::AttachmentOptions;
using achilles::domain::sensing::Encoder;
using achilles::domain::sensing::Gyroscope;
using achilles::interface::AttachmentLists;
using achilles::interface::NamedAttachments;
using achilles::interface::Simulation;
using achilles::test_support::kArmCopies;
using achilles::test_support::LoadArms;
using achilles::test_support::SensorFile;
using achilles::test_support::TempDir;
using achilles::test_support::WriteArms;

namespace {

constexpr float kDt = 0.002F;

void Steps(Simulation& sim, int count) {
  for (int i = 0; i < count; ++i) {
    sim.Step(kDt);
  }
}

}  // namespace

// Each with its name and instance, and the joint it's attached to -- of its
// own instance.
TEST(Attachments, ListsEachOnceByKindWithItsNameAndInstance) {
  TempDir dir;
  dir.Write("enc.arow", SensorFile("enc", "encoder", "arm", "link"));
  WriteArms(dir, {}, {"enc.arow"});
  Simulation sim;
  LoadArms(dir, sim);

  const AttachmentLists lists = sim.Attachments();
  const auto described = [](const auto& list) {
    std::vector<std::string> out;
    out.reserve(list.size());
    for (const auto& attachment : list) {
      out.push_back(
          attachment.name + " " + std::to_string(attachment.instance) + " " +
          attachment.joint.archetype + "/" + attachment.joint.joint + " " +
          std::to_string(attachment.joint.instance)
      );
    }
    return out;
  };
  EXPECT_EQ(
      described(std::get<NamedAttachments<Gyroscope>>(lists)),
      (std::vector<std::string>{
          "gyro 0 arm/link 0", "gyro 1 arm/link 1", "gyro 2 arm/link 2"
      })
  );
  EXPECT_EQ(
      described(std::get<NamedAttachments<Encoder>>(lists)),
      (std::vector<std::string>{
          "enc 0 arm/link 0", "enc 1 arm/link 1", "enc 2 arm/link 2"
      })
  );
  // Nothing else: every other kind's list is empty.
  const std::size_t total = std::apply(
      [](const auto&... each) { return (each.size() + ...); }, lists
  );
  EXPECT_EQ(total, 2 * kArmCopies);
}

// A listed handle is the same row Sensor() finds, copy by copy.
TEST(Attachments, HandsOutTheHandlesSensorFinds) {
  TempDir dir;
  WriteArms(dir);
  Simulation sim;
  LoadArms(dir, sim);
  // Each copy samples at its own period, so after a few ticks each has made
  // a different number of updates, and a handle on the wrong row shows.
  for (std::size_t copy = 0; copy < kArmCopies; ++copy) {
    sim.Sensor<Gyroscope>("gyro", copy)
        .SetConfig(Gyroscope(
            AttachmentOptions{.period = kDt * static_cast<float>(copy + 1)},
            Gyroscope::Params{}
        ));
  }
  const auto gyros = std::get<NamedAttachments<Gyroscope>>(sim.Attachments());
  ASSERT_EQ(gyros.size(), kArmCopies);
  Steps(sim, 6);
  for (const auto& gyro : gyros) {
    EXPECT_EQ(
        gyro.handle.Read().sequence,
        sim.Sensor<Gyroscope>(gyro.name, gyro.instance).Read().sequence
    ) << "copy "
      << gyro.instance;
    EXPECT_EQ(
        gyro.handle.Config().Options().period,
        kDt * static_cast<float>(gyro.instance + 1)
    ) << "copy "
      << gyro.instance;
  }
  // And the periods really did tell them apart.
  EXPECT_NE(gyros[0].handle.Read().sequence, gyros[2].handle.Read().sequence);
}

// Nothing is attached before the sim is built.
TEST(Attachments, ThrowsBeforeInit) {
  Simulation sim;
  EXPECT_THROW((void)sim.Attachments(), std::runtime_error);
}
