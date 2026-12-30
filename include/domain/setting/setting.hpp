// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// How a type lists its .arow settings: what each one is called and which
// member of its Params it fills. interface::AttachmentSettings reads them.

#pragma once

#include <string_view>
#include <tuple>

namespace achilles::domain::setting {

// One setting: its name and the member it fills -- a chain of member
// pointers for a member nested in another, read as the member's own type.
// Example: Setting{"gearbox_efficiency", &Params::losses,
//                  &LossModel::Params::transmission,
//                  &TransmissionLoss::Params::efficiency}
template <typename... Members>
struct Setting {
  // A setting named `setting_name` filling the member `members` lead to.
  //
  // Members: the member-pointer types, outermost first.
  // setting_name: its key in the .arow's `config:`.
  // members: member pointers, each into the last one's type.
  // Example: Setting{"bias", &Params::bias, &Bias::Params::bias}
  constexpr explicit Setting(std::string_view setting_name, Members... members)
      : name(setting_name), path(members...) {}

  std::string_view name;        // the key in the .arow's `config:`
  std::tuple<Members...> path;  // member pointers, outermost first
};

// A flag that picks one of two values for a member, such as an enum.
// Example: FlagChoice{"linear", &Params::motion, Motion::kLinear,
//                     Motion::kRotary}
template <typename Member, typename Value>
struct FlagChoice {
  std::string_view name;  // the flag's key
  Member member;          // the member it sets
  Value if_set;           // its value when the flag is nonzero
  Value if_unset;         // its value otherwise
};
// Deduces a FlagChoice from its fields.
template <typename Member, typename Value>
FlagChoice(std::string_view, Member, Value, Value) -> FlagChoice<Member, Value>;

// The pose an attachment is mounted at on its joint, from "mount" -- or its
// inverse, for a kind that keeps the joint's frame in its own.
// Example: MountSetting{&Params::sensor_from_body, true}
template <typename Member>
struct MountSetting {
  Member member;  // the pose it fills
  bool inverted;  // whether it keeps the mount's inverse
};
// Deduces a MountSetting from its fields.
template <typename Member>
MountSetting(Member, bool) -> MountSetting<Member>;

// A member that lists settings of its own, read under `prefix`: its type
// declares kSettings, and may declare WhyInvalid().
// Example: SettingGroup{"position_", &Params::position_error}
template <typename Member>
struct SettingGroup {
  std::string_view prefix;  // put before each of its settings' names
  Member member;            // the member its settings fill
};
// Deduces a SettingGroup from its fields.
template <typename Member>
SettingGroup(std::string_view, Member) -> SettingGroup<Member>;

}  // namespace achilles::domain::setting
