// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The settings reader is tested through its own reads and through Read<K>
// on real kinds, whose kSettings cover each setting shape: a plain Setting
// and member chain (the error model's), a FlagChoice and prefixed
// SettingGroups (Encoder), and a MountSetting and unprefixed three-axis
// SettingGroup (Gyroscope).
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "domain/math/vector3.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "domain/spatial/transform.hpp"
#include "interface/attachment_settings.hpp"

using achilles::domain::math::Vector3;
using achilles::domain::sensing::Encoder;
using achilles::domain::sensing::Gyroscope;
using achilles::domain::spatial::Transform;
using achilles::interface::AttachmentSettings;

namespace {

using Entries = std::vector<std::pair<std::string, std::vector<double>>>;

}  // namespace

// Each reader returns what was given, or its fallback when absent.
TEST(AttachmentSettings, ReadsEachSettingOrItsDefault) {
  const Entries entries = {
      {"gain", {2.5}},
      {"count", {7}},
      {"on", {1}},
      {"axis", {0, 1, 0}},
  };
  AttachmentSettings settings(entries);
  EXPECT_FLOAT_EQ(settings.Scalar("gain", 0.0F), 2.5F);
  EXPECT_FLOAT_EQ(settings.Scalar("missing", 4.0F), 4.0F);
  EXPECT_EQ(settings.Count("count", 0), 7U);
  EXPECT_TRUE(settings.Flag("on", false));
  const Vector3<float> axis = settings.Vector("axis", {});
  EXPECT_FLOAT_EQ(axis.Y(), 1.0F);
  EXPECT_NO_THROW(settings.Finish());
}

// Every kind reads period, so a scene can set any attachment's rate.
TEST(AttachmentSettings, PeriodIsTheOneOptionEveryAttachmentHas) {
  const Entries entries = {{"period", {0.1}}};
  AttachmentSettings settings(entries);
  EXPECT_FLOAT_EQ(settings.Options().period, 0.1F);
  AttachmentSettings none(Entries{});
  EXPECT_FLOAT_EQ(none.Options().period, 0.0F);
}

// A mount reads translation then rotation, and a long rotation is normalized.
TEST(AttachmentSettings, PoseIsTranslationThenNormalizedRotation) {
  const Entries entries = {{"mount", {1, 2, 3, 2, 0, 0, 0}}};
  AttachmentSettings settings(entries);
  const Transform<float> pose = settings.Pose("mount", {});
  EXPECT_FLOAT_EQ(pose.Translation().Z(), 3.0F);
  EXPECT_FLOAT_EQ(pose.Rotation().W(), 1.0F);
}

// A SettingGroup's prefix reaches every setting of its member's own
// kSettings, member chains included, and leaves the rest at their defaults.
TEST(AttachmentSettings, ErrorModelReadsItsPrefixedSettings) {
  const Entries entries = {
      {"velocity_bias", {0.5}},
      {"velocity_resolution", {0.1}},
      {"velocity_delay_samples", {3}},
  };
  AttachmentSettings settings(entries);
  const Encoder::Params params = settings.Read<Encoder>();
  EXPECT_FLOAT_EQ(params.velocity_error.bias.bias, 0.5F);
  EXPECT_FLOAT_EQ(params.velocity_error.resolution.resolution, 0.1F);
  EXPECT_EQ(params.velocity_error.latency.samples, 3U);
  EXPECT_FLOAT_EQ(params.velocity_error.noise.density, 0.0F);
  EXPECT_FLOAT_EQ(params.position_error.bias.bias, 0.0F);
  EXPECT_NO_THROW(settings.Finish());
}

// An error model's nested settings are reached by their prefixed names.
TEST(AttachmentSettings, ErrorModelReadsPerSampleNoise) {
  const Entries entries = {{"position_noise_sigma", {0.25}}};
  AttachmentSettings settings(entries);
  EXPECT_FLOAT_EQ(
      settings.Read<Encoder>().position_error.sample_noise.sigma, 0.25F
  );
  EXPECT_NO_THROW(settings.Finish());
}

// A FlagChoice picks its set value when the flag is given nonzero, and keeps
// the default otherwise.
TEST(AttachmentSettings, FlagChoicePicksItsValue) {
  const Entries entries = {{"linear", {1}}};
  AttachmentSettings settings(entries);
  EXPECT_EQ(settings.Read<Encoder>().motion, Encoder::Motion::kLinear);
  AttachmentSettings none(Entries{});
  EXPECT_EQ(none.Read<Encoder>().motion, Encoder::Motion::kRotary);
}

// An inverted MountSetting keeps the mount's inverse, and identity when no
// mount is given.
TEST(AttachmentSettings, InvertedMountIsTheMountsInverseOrIdentity) {
  const Entries entries = {{"mount", {1, 2, 3, 1, 0, 0, 0}}};
  AttachmentSettings settings(entries);
  EXPECT_FLOAT_EQ(
      settings.Read<Gyroscope>().sensor_from_body.Translation().Y(), -2.0F
  );
  AttachmentSettings none(Entries{});
  const Transform<float> identity = none.Read<Gyroscope>().sensor_from_body;
  EXPECT_FLOAT_EQ(identity.Translation().Y(), 0.0F);
  EXPECT_FLOAT_EQ(identity.Rotation().W(), 1.0F);
}

// A three-axis error model's bias is three numbers, one per axis.
TEST(AttachmentSettings, AThreeAxisModelsBiasTakesThreeNumbers) {
  const Entries entries = {{"bias", {1, 2, 3}}};
  AttachmentSettings settings(entries);
  EXPECT_FLOAT_EQ(settings.Read<Gyroscope>().error.bias.bias.Z(), 3.0F);
}

// A misspelled setting is refused rather than silently ignored.
TEST(AttachmentSettingsErrors, FinishRejectsASettingNothingRead) {
  const Entries entries = {{"perod", {0.1}}};
  AttachmentSettings settings(entries);
  (void)settings.Options();
  EXPECT_THROW(settings.Finish(), std::invalid_argument);
}

// A vector given two numbers is refused, not read past its end.
TEST(AttachmentSettingsErrors, TheWrongNumberOfValuesThrows) {
  const Entries entries = {{"axis", {1, 0}}};
  AttachmentSettings settings(entries);
  EXPECT_THROW((void)settings.Vector("axis", {}), std::invalid_argument);
}

// A setting with no default must be given.
TEST(AttachmentSettingsErrors, AMissingRequiredVectorThrows) {
  AttachmentSettings settings(Entries{});
  EXPECT_THROW((void)settings.RequiredVector("axis"), std::invalid_argument);
}

// A negative count would wrap to a huge unsigned one.
TEST(AttachmentSettingsErrors, ANegativeCountThrows) {
  const Entries entries = {{"count", {-1}}};
  AttachmentSettings settings(entries);
  EXPECT_THROW((void)settings.Count("count", 0), std::invalid_argument);
}

// A zero rotation can't be normalized into a pose.
TEST(AttachmentSettingsErrors, AZeroRotationThrows) {
  const Entries entries = {{"mount", {0, 0, 0, 0, 0, 0, 0}}};
  AttachmentSettings settings(entries);
  EXPECT_THROW((void)settings.Pose("mount", {}), std::invalid_argument);
}

// A SettingGroup's member is checked with its WhyInvalid once filled.
TEST(AttachmentSettingsErrors, ADelayPastTheCapacityThrows) {
  const Entries entries = {{"position_delay_samples", {1000}}};
  AttachmentSettings settings(entries);
  EXPECT_THROW((void)settings.Read<Encoder>(), std::invalid_argument);
}
