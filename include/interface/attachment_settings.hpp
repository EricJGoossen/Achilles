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
class AttachmentSettings {
 public:
  using Entries = std::span<const std::pair<std::string, std::vector<double>>>;

  explicit AttachmentSettings(Entries entries)
      : entries_(entries), read_(entries.size(), false) {}

  float Scalar(std::string_view key, float fallback) {
    const std::vector<double>* values = Take(key, 1);
    return values == nullptr ? fallback : static_cast<float>((*values)[0]);
  }

  // A true/false setting (the .arow gives true/false or 1/0).
  bool Flag(std::string_view key, bool fallback) {
    const std::vector<double>* values = Take(key, 1);
    return values == nullptr ? fallback : (*values)[0] != 0.0;
  }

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

  domain::math::Vector3<float> Vector(
      std::string_view key, const domain::math::Vector3<float>& fallback
  ) {
    const std::vector<double>* values = Take(key, 3);
    return values == nullptr ? fallback : ToVector(*values);
  }

  // The same, for a setting that has no default.
  domain::math::Vector3<float> RequiredVector(std::string_view key) {
    const std::vector<double>* values = Take(key, 3);
    if (values == nullptr) {
      Fail(key, "is required");
    }
    return ToVector(*values);
  }

  // A pose, given like a joint's fixed_joint_transform: {translation:
  // [x, y, z], rotation: [w, x, y, z]}, seven numbers in that order; the
  // rotation is normalized.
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

  // The options every attachment has (AttachmentOptions): `period`.
  domain::attachment::AttachmentOptions Options() {
    return {Scalar("period", 0.0F)};
  }

  // Where a sensor sits on its body: its `mount`, a pose in the body's frame,
  // identity when absent.

  // One error model (error::ErrorModel), from the settings named
  // `prefix` + scale_error, bias, bias_instability (the random walk's
  // density), noise_density, noise_sigma, range, resolution and delay_samples
  // -- each
  // left off when absent. A three-axis model's scale_error and bias take
  // three numbers.

  // Throws for any setting no read asked for.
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
  template <typename K>
  typename K::Params Read() {
    typename K::Params params{};
    Fill(params, K::kSettings, {});
    return params;
  }

 private:
  // Fills `params` from `settings`, each name under `prefix`.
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
  template <typename T, typename Member, typename... Rest>
  static auto& Follow(T& object, Member member, Rest... rest) {
    if constexpr (sizeof...(Rest) == 0) {
      return object.*member;
    } else {
      return Follow(object.*member, rest...);
    }
  }

  // One setting as its member's own type, or `fallback` when it's absent.
  float ReadValue(std::string_view key, float fallback) {
    return Scalar(key, fallback);
  }
  std::uint32_t ReadValue(std::string_view key, std::uint32_t fallback) {
    return Count(key, fallback);
  }
  bool ReadValue(std::string_view key, bool fallback) {
    return Flag(key, fallback);
  }
  domain::math::Vector3<float> ReadValue(
      std::string_view key, const domain::math::Vector3<float>& fallback
  ) {
    return Vector(key, fallback);
  }
  domain::spatial::Transform<float> ReadValue(
      std::string_view key, const domain::spatial::Transform<float>& fallback
  ) {
    return Pose(key, fallback);
  }

  static domain::math::Vector3<float> ToVector(const std::vector<double>& values
  ) {
    return {
        static_cast<float>(values[0]),
        static_cast<float>(values[1]),
        static_cast<float>(values[2])
    };
  }

  static std::string Key(std::string_view prefix, std::string_view name) {
    return std::string(prefix) + std::string(name);
  }

  // The setting named `key`, marked read, checked to hold `count` numbers;
  // null when it isn't given.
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

  [[noreturn]] void Fail(std::string_view key, const std::string& why) const {
    throw std::invalid_argument(
        "setting '" + std::string(key) + "' " + why + "."
    );
  }

  Entries entries_;
  std::vector<bool> read_;
};

}  // namespace achilles::interface
