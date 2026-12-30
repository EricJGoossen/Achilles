// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Covers domain::setting's descriptors: what a kind's kSettings says about
// each .arow setting, as interface::AttachmentSettings reads them
// (interface_attachment_settings.cpp covers the reading).
#include <gtest/gtest.h>

#include "domain/setting/setting.hpp"

using achilles::domain::setting::FlagChoice;
using achilles::domain::setting::MountSetting;
using achilles::domain::setting::Setting;
using achilles::domain::setting::SettingGroup;

namespace {

struct Inner {
  float gain = 0.0F;  // a nested setting
};
struct Params {
  float rate = 0.0F;  // a plain setting
  Inner inner;        // a nested one
  int mode = 0;       // set by a flag
};

}  // namespace

// A setting keeps its name and its member path, outermost first, so a nested
// value is reached by following each pointer in turn.
TEST(Setting, KeepsItsNameAndMemberPath) {
  const Setting setting{"gain", &Params::inner, &Inner::gain};
  EXPECT_EQ(setting.name, "gain");
  Params params;
  params.*std::get<0>(setting.path).*std::get<1>(setting.path) = 2.0F;
  EXPECT_FLOAT_EQ(params.inner.gain, 2.0F);
}

// A flag choice, mount and group deduce their member types from what
// they're given, so a kind's kSettings needs no template arguments.
TEST(Setting, DescriptorsDeduceTheirMembers) {
  const FlagChoice flag{"fast", &Params::mode, 1, 0};
  EXPECT_EQ(flag.if_set, 1);
  EXPECT_EQ(flag.if_unset, 0);
  const MountSetting mount{&Params::rate, true};
  EXPECT_TRUE(mount.inverted);
  const SettingGroup group{"inner_", &Params::inner};
  EXPECT_EQ(group.prefix, "inner_");
  Params params;
  (params.*group.member).gain = 3.0F;
  EXPECT_FLOAT_EQ(params.inner.gain, 3.0F);
}
