// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

// One sensor or actuator instance of kind K, from the .arow: how anything
// outside the sim talks to it. Found once (Simulation::Sensor, Actuator) and
// kept; copies share the instance, valid until the Simulation is destroyed or
// re-Init()ed. A command, Write()n or Apply()ed, waits for the next Step(),
// which runs the kind before anything integrates. A truth actuator's effort
// lasts one tick; a motor holds its last command.
// Example: auto gyro = sim.Sensor<Gyroscope>("gyro", 0); auto r = gyro.Read();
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

  // Checks `attachment` is a well-formed K and writes it into its row: declared
  // under K's key, its settings read with none left over and accepted by
  // WhyInvalid, and for an actuator an axis its joint can move along.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // attachment: the attachment, as loaded.
  // instance: its archetype instance.
  // entry: its place in K's list.
  // stream: its random stream.
  // Throws: std::invalid_argument naming the attachment and what was wrong.
  // Example: AttachmentHandle<Encoder>::Configure(context, joint, 0, 0, 7);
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

  // The handle for `entry` of K's list.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // entry: its place in K's list.
  // Returns: the handle.
  // Example: auto handle = AttachmentHandle<Encoder>::Find(context, entry);
  template <engine::context::SimContextLike SimStateT>
  static AttachmentHandle Find(const SimStateT& sim_state, std::size_t entry) {
    return AttachmentHandle(
        sim_state.template ViewFor<View>(), RowOf(sim_state, entry)
    );
  }

  // Its latest published output: value, update time and update count. Until its
  // first update on the first Step(), the count is 0 and the value its kind's
  // start. An actuator's value carries the effort the joint got, error
  // included.
  //
  // Returns: the reading.
  // Example: auto reading = gyro.Read();
  auto Read() const {
    return view_.template Load<Field::kPublished, KindOutput<K>>(row_).value;
  }

  // Its state in place, as of the last Step(): for a kind whose output points
  // into its state, like a camera's CameraFrame naming its latest image. Most
  // readers want Read().
  //
  // Returns: the state, valid until the next Step().
  // Example: const auto& images = camera.State();
  const typename K::State& State() const {
    const auto* record =
        view_.template Field<Field::kState>().template Ref<KindState<K>>(row_);
    return record->value;
  }

  // Its current configuration.
  //
  // Returns: a copy of it.
  // Example: float period = gyro.Config().Options().period;
  K Config() const { return view_.template Load<Field::kConfig, K>(row_); }

  // Replaces its configuration and starts it over as Init did: state re-seeded,
  // command and output cleared, so it updates on the next tick. Its random
  // stream carries on.
  //
  // config: the new configuration.
  // Requires: for an actuator, a unit axis its joint can move along; only
  // Configure checks it.
  // Example: gyro.SetConfig(Gyroscope(options, params));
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

  // Replaces the command the next tick reads: how an actuator handle is written
  // (writable_handle.hpp).
  //
  // command: the command.
  // Example: motor.Write(DcMotorCommand::Voltage(12.0F));
  void Write(const Written& command) const
    requires domain::attachment::ActuatorLike<K>
  {
    view_.template Store<Field::kCommand, KindCommand<K>>(
        row_, KindCommand<K>{command}
    );
  }

  // Adds an effort to what the next tick applies, for a kind taking one-tick
  // efforts.
  //
  // effort: in N for a linear actuator, N m for an angular one.
  // Example: torque.Apply(0.5F);
  void Apply(algorithms::ScalarOperationT effort) const
    requires std::same_as<typename K::Command, domain::actuation::EffortCommand>
  {
    auto command = view_.template Load<Field::kCommand, KindCommand<K>>(row_);
    command.value.effort += effort;
    view_.template Store<Field::kCommand, KindCommand<K>>(row_, command);
  }

 private:
  // A handle on `row` of the attachments' View.
  //
  // view: the attachments' View.
  // row: the instance's attachment row.
  // Example: AttachmentHandle(view, RowOf(sim_state, entry))
  AttachmentHandle(View view, std::size_t row) : view_(view), row_(row) {}

  // The attachment row of `entry` of K's list.
  //
  // SimStateT: the SimContext type.
  // sim_state: the sim.
  // entry: its place in K's list.
  // Returns: the row.
  // Example: std::size_t row = RowOf(sim_state, entry);
  template <typename SimStateT>
  static std::size_t RowOf(const SimStateT& sim_state, std::size_t entry) {
    using algorithms::attachment_kinds::AttachmentKinds;
    using algorithms::attachment_kinds::AttachmentOrdering;
    return sim_state.template LayoutFor<AttachmentOrdering>().ToSorted(
        util::kIndexOfV<K, AttachmentKinds>, entry
    );
  }

  View view_;        // the attachments' View
  std::size_t row_;  // in the attachment rows
};

// A sensor's handle.
template <domain::attachment::SensorLike K>
using SensorHandle = AttachmentHandle<K>;
// An actuator's handle.
template <domain::attachment::ActuatorLike K>
using ActuatorHandle = AttachmentHandle<K>;

// A truth force actuator's handle.
using LinearActuator = ActuatorHandle<domain::actuation::truth::Force>;
// A truth torque actuator's handle.
using AngularActuator = ActuatorHandle<domain::actuation::truth::Torque>;

}  // namespace achilles::interface
