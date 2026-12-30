// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What a sensor or actuator kind must declare to be one.

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

#include "util/tmp.hpp"

// What a sensor or actuator kind must declare to be one.
namespace achilles::domain::attachment {

// Declared in attachment.hpp, which includes this file; the concepts below
// only name them.
struct AttachmentTick;
struct AttachmentOptions;
enum class EffortKind : std::uint8_t;

namespace detail {

// The exact member-function types a kind S's hooks must have, given its
// inputs: what the concepts below cast each hook to, so a reordered or
// by-value parameter fails here.
// Example: static_cast<typename SignaturesOf<S>::ReadFn>(&S::Read)
template <typename S, typename InputList>
struct Signatures;

// Signatures for a kind with inputs Inputs...
template <typename S, typename... Inputs>
struct Signatures<S, util::TypeList<Inputs...>> {
  // A sensor's Read(tick, inputs..., state, out).
  using ReadFn =
      void (S::*)(const AttachmentTick&, const typename Inputs::Value&..., typename S::State*, typename S::Output*)
          const;
  // An actuator's Drive(tick, inputs..., command, state, out).
  using DriveFn =
      void (S::*)(const AttachmentTick&, const typename Inputs::Value&..., typename S::Command*, typename S::State*, typename S::Output*)
          const;
  // The optional Initialize(tick, state).
  using InitializeFn =
      void (S::*)(const AttachmentTick&, typename S::State*) const;
  // The optional InitializeOutput(tick, inputs..., out).
  using InitializeOutputFn =
      void (S::*)(const AttachmentTick&, const typename Inputs::Value&..., typename S::Output*)
          const;
};

// Kind S's signatures, from its own InputList.
template <typename S>
using SignaturesOf = Signatures<S, typename S::InputList>;

// The exact type a scanning kind's Observe must have, given its own and its
// scene's inputs.
// Example: static_cast<SceneSignatures<S, In, Scene>::ObserveFn>(&S::Observe)
template <typename S, typename InputList, typename SceneList>
struct SceneSignatures;

template <typename S, typename... Inputs, typename... SceneIns>
struct SceneSignatures<
    S,
    util::TypeList<Inputs...>,
    util::TypeList<SceneIns...>> {
  // Observe(tick, inputs..., scene values..., state).
  using ObserveFn =
      void (S::*)(const AttachmentTick&, const typename Inputs::Value&..., const typename SceneIns::Value&..., typename S::State*)
          const;
};

// Guarantees T can be stored whole in the sim's memory: trivially copyable
// and default-constructible.
template <typename T>
concept StorableLike =
    std::is_trivially_copyable_v<T> && std::is_default_constructible_v<T>;

// Guarantees what every kind has: a name for its .arow list, records it can
// be stored as (StorableLike), and its settings: a Params and the kSettings
// that fill it (domain/setting/setting.hpp).
template <typename S>
concept KindLike =
    requires {
      { S::kListName } -> std::convertible_to<std::string_view>;
    } && StorableLike<S> && StorableLike<typename S::State> &&
    StorableLike<typename S::Command> && StorableLike<typename S::Output> &&
    requires {
      typename S::Params;
      S::kSettings;
    };

}  // namespace detail

// Guarantees S is a sensor kind: derives from its own Sensor<S, ...>, reads
// at least one quantity, and declares Read with exactly the parameter list
// its declarations imply (reordering or taking by value fails here, not deep
// inside the generated Op).
template <typename S>
concept SensorLike =
    requires {
      typename S::SensorBase;
      typename S::DerivedType;
    } && std::same_as<typename S::DerivedType, S> &&
    std::derived_from<S, typename S::SensorBase> && detail::KindLike<S> &&
    (S::kInputCount > 0) && requires {
      static_cast<typename detail::SignaturesOf<S>::ReadFn>(&S::Read);
    };

// Guarantees S is an actuator kind: derives from its own Actuator<S, ...>,
// names its effort, reports it, and declares Drive the same exact way.
template <typename S>
concept ActuatorLike =
    requires {
      typename S::ActuatorBase;
      typename S::DerivedType;
      { S::kEffort } -> std::convertible_to<EffortKind>;
    } && std::same_as<typename S::DerivedType, S> &&
    std::derived_from<S, typename S::ActuatorBase> && detail::KindLike<S> &&
    requires(typename S::Output& out) {
      { out.effort } -> std::convertible_to<float>;
    } && requires {
      static_cast<typename detail::SignaturesOf<S>::DriveFn>(&S::Drive);
    };

// Guarantees S is a sensor or actuator kind.
template <typename S>
concept AttachmentLike = SensorLike<S> || ActuatorLike<S>;

// Detects the optional Initialize, matched the same exact way.
template <typename S>
concept AttachmentHasInit = AttachmentLike<S> && requires {
  static_cast<typename detail::SignaturesOf<S>::InitializeFn>(&S::Initialize);
};

// Detects the optional InitializeOutput, matched the same exact way.
template <typename S>
concept AttachmentHasOutputInit = AttachmentLike<S> && requires {
  static_cast<typename detail::SignaturesOf<S>::InitializeOutputFn>(
      &S::InitializeOutput
  );
};

// Detects a scanning sensor kind: a SensorLike that declares a Scene and an
// Observe matching its declarations exactly.
template <typename S>
concept SensorHasScene =
    SensorLike<S> && requires { typename S::Scene::List; } && requires {
      static_cast<typename detail::SceneSignatures<
          S,
          typename S::InputList,
          typename S::Scene::List>::ObserveFn>(&S::Observe);
    };

}  // namespace achilles::domain::attachment
