// The handle for one sensor or actuator.
// Doc: docs/code/interface_attachment_handle.md

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/attachment/attachment_ops.hpp"
#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/layout/joint_records.hpp"
#include "engine/context/sim_context.hpp"
#include "interface/attachment_settings.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::interface {

// One sensor or actuator instance of kind K, found once (Simulation::Sensor,
// Simulation::Actuator) and kept: the way anything outside the sim talks to
// one. Cheap enough to copy -- copies share the instance -- and valid until the
// Simulation that made it is destroyed or re-Init()ed. Every instance comes
// from the .arow.
//
// A command -- Write()n, or for a truth actuator Apply()ed -- waits in the
// instance's row for the next Step(), which runs its kind and puts the effort
// on the joint before anything integrates. What a command does after that is
// its kind's: a truth actuator's effort lasts the one tick, so it must be
// given again before every Step(), and a motor holds its last command.
template <domain::attachment::AttachmentLike K>
class AttachmentHandle {
  using View = algorithms::attachment::AttachmentView;
  using Field = algorithms::attachment::AttachmentField;
  template <typename Kind>
  using KindState = algorithms::attachment_kinds::KindState<Kind>;
  template <typename Kind>
  using KindCommand = algorithms::attachment_kinds::KindCommand<Kind>;
  template <typename Kind>
  using KindOutput = algorithms::attachment_kinds::KindOutput<Kind>;

 public:
  // What it's a handle to.
  using Kind = K;
  // What Write() takes: its kind's command. Only an actuator's handle has
  // Write().
  using Written = typename K::Command;

  // The `kind:` an .arow declares one under.
  static constexpr std::string_view kListName = K::kListName;

  // Checks `attachment` is a well-formed K -- declared under K's key, with
  // settings K's kSettings read and its WhyInvalid accepts, a setting it
  // doesn't read rejected so a typo doesn't silently do nothing, and for an
  // actuator an axis its joint can move along -- and writes it into its row:
  // `entry` of K's list, on instance `instance` of its archetype, with `stream`
  // as its random stream. Throws std::invalid_argument naming the attachment,
  // whatever was wrong with it.
  template <engine::context::SimContextLike SimStateT>
  static void Configure(
      const SimStateT& sim_state,
      const domain::layout::JointAttachment& attachment,
      std::size_t instance,
      std::size_t entry,
      std::uint64_t stream
  ) {
    if (!attachment.DeclaredAs(K::kKey)) {
      throw std::invalid_argument(
          attachment.key + " '" + attachment.name + "': kind '" +
          attachment.list + "' needs a file declaring '" +
          std::string(K::kKey) + ":'."
      );
    }
    try {
      AttachmentSettings settings(attachment.config);
      const domain::attachment::AttachmentOptions options = settings.Options();
      const typename K::Params params = settings.template Read<K>();
      if constexpr (requires { K::WhyInvalid(params); }) {
        if (const std::optional<std::string> why = K::WhyInvalid(params)) {
          throw std::invalid_argument(*why);
        }
      }
      K kind = [&] {
        if constexpr (domain::attachment::ActuatorLike<K>) {
          return K(options, settings.RequiredVector("axis"), params);
        } else {
          return K(options, params);
        }
      }();
      settings.Finish();
      const View view = sim_state.template ViewFor<View>();
      if constexpr (domain::attachment::ActuatorLike<K>) {
        using algorithms::attachment::kInputFieldOf;
        using algorithms::attachment_kinds::SubspaceInput;
        const std::optional<std::string> why =
            kind.WhyInvalidAxis(view.template Load<
                                kInputFieldOf<SubspaceInput>,
                                algorithms::ScalarOperationT>(
                sim_state
                    .template LayoutFor<policy::ordering::TopologicalOrdering>()
                    .ToSorted(instance, attachment.joint)
            ));
        if (why.has_value()) {
          throw std::invalid_argument(*why);
        }
        kind.NormalizeAxis();
      }
      kind.SetStream(stream);
      view.template Store<Field::kConfig, K>(RowOf(sim_state, entry), kind);
    } catch (const std::invalid_argument& e) {
      throw std::invalid_argument(
          std::string(K::kKey) + " '" + attachment.name + "': " + e.what()
      );
    }
  }

  // The handle for `entry` of kind K's list.
  template <engine::context::SimContextLike SimStateT>
  static AttachmentHandle Find(const SimStateT& sim_state, std::size_t entry) {
    return AttachmentHandle(
        sim_state.template ViewFor<View>(), RowOf(sim_state, entry)
    );
  }

  // Its latest published output: its value, when it last updated, and how many
  // updates it has made. Until its first update, on the first Step(), the
  // sequence is 0 and the value is what its kind starts from (see
  // algorithms::attachment::InitOp). An actuator's value carries the effort the
  // joint got, error included.
  auto Read() const {
    return view_.template Load<Field::kPublished, KindOutput<K>>(row_).value;
  }

  // Its state, in place, as of the last Step() -- what its kind keeps between
  // updates. Most readers want Read(); this is for a kind whose output points
  // into its state rather than copying it (a camera's CameraFrame names which
  // of its images is the latest). Valid until the next Step().
  const typename K::State& State() const {
    return view_.template Field<Field::kState>()
        .template Ref<KindState<K>>(row_)
        ->value;
  }

  // Its current configuration.
  K Config() const { return view_.template Load<Field::kConfig, K>(row_); }

  // Replaces its configuration and starts it over, as Init did: its state is
  // re-seeded by its Initialize, and its command and output cleared, so it
  // updates again on the next tick. Its random stream carries on. For an
  // actuator, `config`'s axis must be unit length and one its joint can move
  // along: only Configure checks that.
  void SetConfig(K config) const {
    config.SetStream(Config().Stream());
    view_.template Store<Field::kConfig, K>(row_, config);

    // In place: a kind's state can be megabytes (a camera's images), too big
    // for a temporary.
    KindState<K>* state =
        view_.template Field<Field::kState>().template Ref<KindState<K>>(row_);
    std::construct_at(state);
    domain::attachment::Attachment::InitializeState(config, &state->value);
    view_.template Store<Field::kCommand, KindCommand<K>>(
        row_, KindCommand<K>{}
    );
    view_.template Store<Field::kOutput, KindOutput<K>>(row_, KindOutput<K>{});
    view_.template Store<Field::kPublished, KindOutput<K>>(
        row_, KindOutput<K>{}
    );
  }

  // Replaces the command the next tick reads: what an actuator handle is
  // written with (interface/writable_handle.hpp).
  void Write(const Written& command) const
    requires domain::attachment::ActuatorLike<K>
  {
    view_.template Store<Field::kCommand, KindCommand<K>>(
        row_, KindCommand<K>{command}
    );
  }

  // Adds `effort` (N for a linear actuator, N*m for an angular one) to what
  // the next tick applies, for a kind taking one-tick efforts.
  void Apply(algorithms::ScalarOperationT effort) const
    requires std::same_as<typename K::Command, domain::actuation::EffortCommand>
  {
    auto command = view_.template Load<Field::kCommand, KindCommand<K>>(row_);
    command.value.effort += effort;
    view_.template Store<Field::kCommand, KindCommand<K>>(row_, command);
  }

 private:
  AttachmentHandle(View view, std::size_t row) : view_(view), row_(row) {}

  template <typename SimStateT>
  static std::size_t RowOf(const SimStateT& sim_state, std::size_t entry) {
    using algorithms::attachment_kinds::AttachmentKinds;
    using algorithms::attachment_kinds::AttachmentOrdering;
    return sim_state.template LayoutFor<AttachmentOrdering>().ToSorted(
        util::kIndexOfV<K, AttachmentKinds>, entry
    );
  }

  View view_;
  std::size_t row_;  // in the attachment rows
};

// The same handle, by what it's a handle to.
template <domain::attachment::SensorLike K>
using SensorHandle = AttachmentHandle<K>;
template <domain::attachment::ActuatorLike K>
using ActuatorHandle = AttachmentHandle<K>;

using LinearActuator = ActuatorHandle<domain::actuation::truth::Force>;
using AngularActuator = ActuatorHandle<domain::actuation::truth::Torque>;

}  // namespace achilles::interface
