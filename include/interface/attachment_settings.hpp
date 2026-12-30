// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Reads an attachment's .arow settings (`config:`): each by name, checked,
// and every one of a kind's kSettings filled into its Params. Anything wrong
// with them throws std::invalid_argument, naming the setting.

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include "domain/attachment/attachment.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"
#include "domain/setting/setting.hpp"
#include "domain/spatial/transform.hpp"

namespace achilles::interface {

// One attachment's settings, as its .arow file gives them. Every setting given
// must be read: Finish throws for any left over, so a misspelled one doesn't
// silently do nothing.
// Example: Lidar::Params params = AttachmentSettings(entries).Read<Lidar>();
class AttachmentSettings {
 public:
  // Each setting's name and numbers.
  using Entries = std::span<const std::pair<std::string, std::vector<double>>>;

  // Settings over an attachment's entries, none read yet.
  //
  // entries: each setting's name and numbers, which must outlive this.
  // Example: AttachmentSettings settings(attachment.settings);
  explicit AttachmentSettings(Entries entries)
      : entries_(entries), read_(entries.size(), false) {}

  // A one-number setting.
  //
  // key: the setting's name.
  // fallback: the value when it's absent.
  // Returns: the setting, or fallback.
  // Throws: std::invalid_argument when it holds more than one number.
  // Example: float period = settings.Scalar("period", 0.0F);
  float Scalar(std::string_view key, float fallback) {
    const std::vector<double>* values = Take(key, 1);
    return values == nullptr ? fallback : static_cast<float>((*values)[0]);
  }

  // A true/false setting; the .arow gives true/false or 1/0.
  //
  // key: the setting's name.
  // fallback: the value when it's absent.
  // Returns: the setting, or fallback.
  // Throws: std::invalid_argument when it holds more than one number.
  // Example: bool multi = settings.Flag("multi_turn", true);
  bool Flag(std::string_view key, bool fallback) {
    const std::vector<double>* values = Take(key, 1);
    return values == nullptr ? fallback : (*values)[0] != 0.0;
  }

  // A whole-number setting.
  //
  // key: the setting's name.
  // fallback: the value when it's absent.
  // Returns: the setting, truncated, or fallback.
  // Throws: std::invalid_argument when it's negative or not one number.
  // Example: std::uint32_t rays = settings.Count("rays", 360);
  std::uint32_t Count(std::string_view key, std::uint32_t fallback) {
    const std::vector<double>* values = Take(key, 1);
    if (values == nullptr) {
      return fallback;
    }
    if ((*values)[0] < 0.0) {
      Fail(key, "must not be negative");
    }
    return static_cast<std::uint32_t>((*values)[0]);
  }

  // A three-number setting.
  //
  // key: the setting's name.
  // fallback: the value when it's absent.
  // Returns: the setting, or fallback.
  // Throws: std::invalid_argument when it doesn't hold three numbers.
  // Example: auto axis = settings.Vector("axis", {0, 0, 1});
  domain::math::Vector3<float> Vector(
      std::string_view key, const domain::math::Vector3<float>& fallback
  ) {
    const std::vector<double>* values = Take(key, 3);
    return values == nullptr ? fallback : ToVector(*values);
  }

  // A three-number setting with no default.
  //
  // key: the setting's name.
  // Returns: the setting.
  // Throws: std::invalid_argument when it's absent or not three numbers.
  // Example: auto axis = settings.RequiredVector("axis");
  domain::math::Vector3<float> RequiredVector(std::string_view key) {
    const std::vector<double>* values = Take(key, 3);
    if (values == nullptr) {
      Fail(key, "is required");
    }
    return ToVector(*values);
  }

  // A pose, given like a joint's fixed_joint_transform: {translation:
  // [x, y, z], rotation: [w, x, y, z]}, seven numbers; the rotation is
  // normalized.
  //
  // key: the setting's name.
  // fallback: the value when it's absent.
  // Returns: the pose, or fallback.
  // Throws: std::invalid_argument when it isn't seven numbers or its rotation
  // is zero.
  // Example: auto mount = settings.Pose("mount", Transform<float>::Identity());
  domain::spatial::Transform<float> Pose(
      std::string_view key, const domain::spatial::Transform<float>& fallback
  ) {
    const std::vector<double>* values = Take(key, 7);
    if (values == nullptr) {
      return fallback;
    }
    const auto at = [&](std::size_t i) {
      return static_cast<float>((*values)[i]);
    };
    const domain::math::Quaternion<float> rotation(at(3), at(4), at(5), at(6));
    if (rotation.Norm() <= 0.0F) {
      Fail(key, "must not have a zero rotation");
    }
    return {
        domain::math::Vector3<float>(at(0), at(1), at(2)), rotation.Normalize()
    };
  }

  // The options every attachment has: `period`.
  //
  // Returns: the options.
  // Throws: std::invalid_argument when `period` isn't one number.
  // Example: AttachmentOptions options = settings.Options();
  domain::attachment::AttachmentOptions Options() {
    return {Scalar("period", 0.0F)};
  }

  // Checks every given setting was read.
  //
  // Throws: std::invalid_argument naming the first setting no read asked for.
  // Example: settings.Finish();
  void Finish() const {
    for (std::size_t i = 0; i < entries_.size(); ++i) {
      if (!read_[i]) {
        throw std::invalid_argument(
            "unknown setting '" + entries_[i].first + "'."
        );
      }
    }
  }

  // Kind K's params: each of its kSettings read, or left at its default.
  //
  // K: the kind.
  // Returns: the params.
  // Throws: std::invalid_argument for a malformed setting or an invalid group.
  // Example: Lidar::Params params = settings.Read<Lidar>();
  template <typename K>
  typename K::Params Read() {
    typename K::Params params{};
    Fill(params, K::kSettings, {});
    return params;
  }

 private:
  // Fills `params` from `settings`, each name under `prefix`.
  //
  // Params: the params type.
  // Settings: the settings' types.
  // params: (out) the params.
  // settings: the kind's or group's kSettings.
  // prefix: the names' prefix, or empty.
  // Throws: std::invalid_argument for a malformed setting.
  // Example: Fill(params, K::kSettings, {});
  template <typename Params, typename... Settings>
  void Fill(
      Params& params,
      const std::tuple<Settings...>& settings,
      std::string_view prefix
  ) {
    std::apply(
        [&](const auto&... each) { (FillOne(params, each, prefix), ...); },
        settings
    );
  }

  // Reads one plain setting into the member its path names.
  //
  // Params: the params type.
  // Members: the path's member pointer types.
  // params: (out) the params.
  // setting: the setting.
  // prefix: its name's prefix.
  // Throws: std::invalid_argument for a malformed setting.
  // Example: FillOne(params, setting, prefix);
  template <typename Params, typename... Members>
  void FillOne(
      Params& params,
      const domain::setting::Setting<Members...>& setting,
      std::string_view prefix
  ) {
    auto& target = std::apply(
        [&](auto... members) -> auto& { return Follow(params, members...); },
        setting.path
    );
    target = ReadValue(Key(prefix, setting.name), target);
  }

  // Reads a flag into a two-valued member: if_set when true, else if_unset.
  //
  // Params: the params type.
  // Member: the member pointer's type.
  // Value: the member's type.
  // params: (out) the params.
  // choice: the flag choice.
  // prefix: its name's prefix.
  // Throws: std::invalid_argument for a malformed flag.
  // Example: FillOne(params, choice, prefix);
  template <typename Params, typename Member, typename Value>
  void FillOne(
      Params& params,
      const domain::setting::FlagChoice<Member, Value>& choice,
      std::string_view prefix
  ) {
    Value& target = params.*choice.member;
    target = Flag(Key(prefix, choice.name), target == choice.if_set)
                 ? choice.if_set
                 : choice.if_unset;
  }

  // Reads the `mount` pose into a member, inverted if the kind stores it so.
  //
  // Params: the params type.
  // Member: the member pointer's type.
  // params: (out) the params.
  // mount: the mount setting.
  // prefix: its name's prefix.
  // Throws: std::invalid_argument for a malformed pose.
  // Example: FillOne(params, mount, prefix);
  template <typename Params, typename Member>
  void FillOne(
      Params& params,
      const domain::setting::MountSetting<Member>& mount,
      std::string_view prefix
  ) {
    const domain::spatial::Transform<float> pose =
        Pose(Key(prefix, "mount"), {});
    params.*mount.member = mount.inverted ? pose.Inverse() : pose;
  }

  // Reads a nested group under its prefix, then checks it.
  //
  // Params: the params type.
  // Member: the member pointer's type.
  // params: (out) the params.
  // group: the group setting.
  // prefix: the outer prefix.
  // Throws: std::invalid_argument for a malformed setting, or with WhyInvalid's
  // reason.
  // Example: FillOne(params, group, prefix);
  template <typename Params, typename Member>
  void FillOne(
      Params& params,
      const domain::setting::SettingGroup<Member>& group,
      std::string_view prefix
  ) {
    auto& member = params.*group.member;
    using Group = std::remove_cvref_t<decltype(member)>;
    const std::string group_prefix = Key(prefix, group.prefix);
    Fill(member, Group::kSettings, group_prefix);
    if constexpr (requires { member.WhyInvalid(); }) {
      if (const std::optional<std::string> why = member.WhyInvalid()) {
        throw std::invalid_argument(
            "settings '" + group_prefix + "...': " + *why
        );
      }
    }
  }

  // The member a chain of member pointers names inside `object`.
  //
  // T: the object's type.
  // Member: the first member pointer's type.
  // Rest: the rest's types.
  // object: the object.
  // member: the first member pointer.
  // rest: the rest.
  // Returns: the member.
  // Example: float& range = Follow(params, &Params::scan, &Scan::range);
  template <typename T, typename Member, typename... Rest>
  static auto& Follow(T& object, Member member, Rest... rest) {
    if constexpr (sizeof...(Rest) == 0) {
      return object.*member;
    } else {
      return Follow(object.*member, rest...);
    }
  }

  // A setting read as a float (Scalar).
  //
  // key: the setting's name.
  // fallback: the value when it's absent.
  // Returns: the setting, or fallback.
  // Throws: std::invalid_argument when it's malformed.
  // Example: target = ReadValue(key, target);
  float ReadValue(std::string_view key, float fallback) {
    return Scalar(key, fallback);
  }
  // Forwards to Count.
  std::uint32_t ReadValue(std::string_view key, std::uint32_t fallback) {
    return Count(key, fallback);
  }
  // Forwards to Flag.
  bool ReadValue(std::string_view key, bool fallback) {
    return Flag(key, fallback);
  }
  // Forwards to Vector.
  domain::math::Vector3<float> ReadValue(
      std::string_view key, const domain::math::Vector3<float>& fallback
  ) {
    return Vector(key, fallback);
  }
  // Forwards to Pose.
  domain::spatial::Transform<float> ReadValue(
      std::string_view key, const domain::spatial::Transform<float>& fallback
  ) {
    return Pose(key, fallback);
  }

  // Three numbers as a vector.
  //
  // values: the numbers, at least three.
  // Returns: the vector.
  // Example: ToVector(*values)
  static domain::math::Vector3<float> ToVector(const std::vector<double>& values
  ) {
    return {
        static_cast<float>(values[0]),
        static_cast<float>(values[1]),
        static_cast<float>(values[2])
    };
  }

  // A setting's full name.
  //
  // prefix: the group prefix, or empty.
  // name: the setting's own name.
  // Returns: prefix then name.
  // Example: Key("noise_", "stddev")
  static std::string Key(std::string_view prefix, std::string_view name) {
    return std::string(prefix) + std::string(name);
  }

  // The setting named `key`, marked read and checked to hold `count` numbers.
  //
  // key: the setting's name.
  // count: how many numbers it must hold.
  // Returns: its numbers, or nullptr when it isn't given.
  // Throws: std::invalid_argument when it holds another count.
  // Example: const auto* values = Take(key, 3);
  const std::vector<double>* Take(std::string_view key, std::size_t count) {
    for (std::size_t i = 0; i < entries_.size(); ++i) {
      if (entries_[i].first == key) {
        read_[i] = true;
        if (entries_[i].second.size() != count) {
          Fail(key, "takes " + std::to_string(count) + " number(s)");
        }
        return &entries_[i].second;
      }
    }
    return nullptr;
  }

  // Throws for a bad setting.
  //
  // key: the setting's name.
  // why: what's wrong, completing "setting 'key' ...".
  // Throws: std::invalid_argument, always.
  // Example: Fail(key, "is required");
  [[noreturn]] void Fail(std::string_view key, const std::string& why) const {
    throw std::invalid_argument(
        "setting '" + std::string(key) + "' " + why + "."
    );
  }

  Entries entries_;         // every setting given
  std::vector<bool> read_;  // which of them a read asked for
};

}  // namespace achilles::interface
