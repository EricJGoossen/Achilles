// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A DC motor and its driver.

#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

#include "domain/actuation/actuator.hpp"
#include "domain/error/error_model.hpp"
#include "domain/error/loss_model.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/setting/setting.hpp"

namespace achilles::domain::actuation {

// What a motor's driver is told, held until the next command: a current, or a
// voltage across the winding.
// Example: motor.Write(DcMotorCommand::Current(1.5F));
struct DcMotorCommand {
  // What the command's value is.
  enum class Mode : std::uint8_t {
    kCurrent,  // a current to track, A
    kVoltage,  // a voltage across the winding, V
  };

  // A current command.
  //
  // amps: the current to track, in A.
  // Returns: the command.
  // Example: motor.Write(DcMotorCommand::Current(1.0F));
  static DcMotorCommand Current(float amps) { return {Mode::kCurrent, amps}; }
  // A voltage command.
  //
  // volts: the voltage across the winding, in V, clamped to the bus.
  // Returns: the command.
  // Example: motor.Write(DcMotorCommand::Voltage(12.0F));
  static DcMotorCommand Voltage(float volts) { return {Mode::kVoltage, volts}; }

  Mode mode = Mode::kCurrent;  // what `value` is
  float value = 0.0F;          // A or V
};

// What a motor keeps between updates: each of its effects' state.
// Example: DcMotorState state;
struct DcMotorState {
  domain::error::SpeedCurve::State speed_curve;         // the bus's limit
  domain::error::Saturate<float>::State current_limit;  // the driver's
  domain::error::LossModel::State losses;               // the mechanism's
  domain::error::ErrorModel<float>::State error;        // the torque's
  float temperature = 0.0F;      // the winding's, degC, ambient at first
  bool thermal_started = false;  // whether `temperature` is set yet
};

// One update: the torque the joint got, and what a controller's current and
// temperature feedback report.
// Example: float amps = motor.Read().value.current;
struct DcMotorOutput {
  float effort = 0.0F;       // N*m, at the joint
  float current = 0.0F;      // A, in the winding
  float temperature = 0.0F;  // degC, of the winding
};

// A DC motor driving its joint through a gearbox: brushed, or brushless behind
// a driver whose current loop makes it behave like one. A current command is
// tracked instantly; a voltage sets the current through the resistance, less
// back-EMF. Kt and the gear ratio carry it to the joint; the speed curve,
// current limit, losses and error are effects. Constants are at the rotor, as
// datasheets give them; `gear_ratio` 1/19 is 19:1. The winding heats with its
// I^2 R loss through a first-order thermal model, as a datasheet's thermal
// section gives it, and only reports it: resistance doesn't change with it.
// Example:
// sim.Actuator<DcMotor>("left_motor").Write(DcMotorCommand::Current(1));
class DcMotor : public Actuator<
                    DcMotor,
                    SimInputs<quantity::JointVelocity, quantity::JointSubspace>,
                    DcMotorState,
                    DcMotorCommand,
                    DcMotorOutput> {
 public:
  using Velocity = quantity::JointVelocity::Value;
  using Subspace = quantity::JointSubspace::Value;
  using ErrorModel = domain::error::ErrorModel<float>;

  static constexpr EffortKind kEffort = EffortKind::kAngular;  // what it pushes
  static constexpr std::string_view kListName = "dc_motor";    // its .arow kind

  // Its settings, at the rotor.
  // Example: DcMotor::Params{.torque_constant = 0.03F, .gear_ratio = 0.1F, ...}
  struct Params {
    float torque_constant = 0.0F;       // Kt, N*m per A
    float back_emf_constant = 0.0F;     // Ke, V per rad/s
    float resistance = 1.0F;            // ohm, phase to phase
    float bus_voltage = 0.0F;           // V
    float max_current = 0.0F;           // A, the driver's limit
    float gear_ratio = 1.0F;            // output turns per rotor turn
    float ambient_temperature = 25.0F;  // degC
    float thermal_resistance = 0.0F;  // K/W, winding to ambient; 0: no heating
    float thermal_time_constant = 60.0F;      // s
    domain::error::LossModel::Params losses;  // friction and gearbox loss
    ErrorModel::Params error;                 // on the joint's torque, N*m
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::Setting{"torque_constant", &Params::torque_constant},
      setting::Setting{"back_emf_constant", &Params::back_emf_constant},
      setting::Setting{"resistance", &Params::resistance},
      setting::Setting{"bus_voltage", &Params::bus_voltage},
      setting::Setting{"max_current", &Params::max_current},
      setting::Setting{"gear_ratio", &Params::gear_ratio},
      setting::Setting{"ambient_temperature", &Params::ambient_temperature},
      setting::Setting{"thermal_resistance", &Params::thermal_resistance},
      setting::Setting{"thermal_time_constant", &Params::thermal_time_constant},
      setting::Setting{
          "gearbox_efficiency",
          &Params::losses,
          &domain::error::LossModel::Params::transmission,
          &domain::error::TransmissionLoss::Params::efficiency
      },
      setting::Setting{
          "viscous_friction",
          &Params::losses,
          &domain::error::LossModel::Params::viscous,
          &domain::error::ViscousFriction::Params::coefficient
      },
      setting::Setting{
          "coulomb_friction",
          &Params::losses,
          &domain::error::LossModel::Params::coulomb,
          &domain::error::CoulombFriction::Params::level
      },
      setting::Setting{
          "coulomb_smoothing",
          &Params::losses,
          &domain::error::LossModel::Params::coulomb,
          &domain::error::CoulombFriction::Params::smoothing
      },
      setting::SettingGroup{"", &Params::error},
  };

  // What's wrong with `params` -- a motor constant that must be positive and
  // isn't, a gearbox efficiency outside (0, 1], or a negative loss or thermal
  // resistance -- or nothing.
  //
  // params: its settings.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = DcMotor::WhyInvalid(params)) { throw ...; }
  static std::optional<std::string> WhyInvalid(const Params& params) {
    const auto& losses = params.losses;
    if (params.torque_constant <= 0.0F || params.bus_voltage <= 0.0F ||
        params.max_current <= 0.0F || params.resistance <= 0.0F ||
        params.gear_ratio <= 0.0F || losses.coulomb.smoothing <= 0.0F ||
        params.thermal_time_constant <= 0.0F) {
      return "DcMotor: torque_constant, bus_voltage, max_current, resistance, "
             "gear_ratio, coulomb_smoothing and thermal_time_constant must be "
             "positive.";
    }
    if (losses.transmission.efficiency <= 0.0F ||
        losses.transmission.efficiency > 1.0F) {
      return "DcMotor: gearbox_efficiency must be in (0, 1].";
    }
    if (params.back_emf_constant < 0.0F || losses.viscous.coefficient < 0.0F ||
        losses.coulomb.level < 0.0F || params.thermal_resistance < 0.0F) {
      return "DcMotor: back_emf_constant, viscous_friction, coulomb_friction "
             "and thermal_resistance must not be negative.";
    }
    return std::nullopt;
  }

  // A motor from its settings, its speed curve and current limit worked out
  // once.
  //
  // options: its period.
  // axis: what it turns about, in its joint's frame.
  // params: its constants, losses and error.
  // Requires: WhyInvalid(params) is empty.
  // Example: DcMotor motor(options, Vector3<float>::UnitZ(), params);
  DcMotor() = default;
  // Requires: WhyInvalid(params) is empty.
  DcMotor(
      AttachmentOptions options,
      const domain::math::Vector3<float>& axis,
      const Params& params
  )
      : Actuator(options, axis), params_(params) {
    assert(!WhyInvalid(params_) && "DcMotor: invalid params.");
    speed_curve_.stall = params_.bus_voltage / params_.resistance;
    speed_curve_.free_rate =
        params_.back_emf_constant > 0.0F
            ? params_.bus_voltage / params_.back_emf_constant
            : std::numeric_limits<float>::infinity();
    current_limit_.limit = params_.max_current;
  }

  // One update: the command becomes a current, through the speed curve and the
  // current limit; Kt makes it rotor torque, through the losses; the gearbox
  // carries it to the joint, through its error.
  //
  // tick: this tick, keying its noise.
  // qd: its joint's generalized velocity.
  // subspace: its joint's S.
  // command: the standing command, held.
  // state: (out) its effects' state.
  // out: (out) the effort, current and winding temperature.
  // Example: motor.Drive(tick, qd, s, &command, &state, &out);
  void Drive(
      const AttachmentTick& tick,
      const Velocity& qd,
      const Subspace& subspace,
      DcMotorCommand* command,
      DcMotorState* state,
      DcMotorOutput* out
  ) const {
    using domain::error::LossModel;
    using domain::error::Saturate;
    using domain::error::SpeedCurve;
    domain::random::CounterRng rng(tick.stream, tick.tick);
    const float rotor_rate = Rate(subspace, qd) / params_.gear_ratio;

    float current = command->value;
    if (command->mode == DcMotorCommand::Mode::kVoltage) {
      const float volts =
          std::clamp(command->value, -params_.bus_voltage, params_.bus_voltage);
      current = (volts - (params_.back_emf_constant * rotor_rate)) /
                params_.resistance;
    }
    current = SpeedCurve::Apply(
        speed_curve_, state->speed_curve, rng, tick.dt, rotor_rate, current
    );
    current = Saturate<float>::Apply(
        current_limit_, state->current_limit, rng, tick.dt, current
    );
    out->current = current;
    out->temperature = Heat(tick.dt, current, state);

    const float rotor_torque = LossModel::Apply(
        params_.losses,
        state->losses,
        rng,
        tick.dt,
        rotor_rate,
        params_.torque_constant * current
    );
    out->effort = ErrorModel::Apply(
        params_.error,
        state->error,
        rng,
        tick.dt,
        rotor_torque / params_.gear_ratio
    );
  }

  // Its settings, as configured.
  const Params& GetParams() const { return params_; }

 private:
  // One step of the winding's thermal model: toward ambient plus its I^2 R
  // loss through the thermal resistance, integrated exactly over dt, so any
  // step is stable.
  //
  // dt: the step, in s.
  // current: the winding's, in A.
  // state: (out) the temperature so far.
  // Returns: the new temperature, in degC.
  // Example: out->temperature = Heat(tick.dt, current, state);
  float Heat(float dt, float current, DcMotorState* state) const {
    if (!state->thermal_started) {
      state->thermal_started = true;
      state->temperature = params_.ambient_temperature;
    }
    if (params_.thermal_resistance > 0.0F) {
      const float loss = current * current * params_.resistance;
      const float settled =
          params_.ambient_temperature + (loss * params_.thermal_resistance);
      const float blend = 1.0F - std::exp(-dt / params_.thermal_time_constant);
      state->temperature += (settled - state->temperature) * blend;
    }
    return state->temperature;
  }

  Params params_;  // its settings
  // The bus voltage's limit on current: V / R at rest, none at V / Ke.
  domain::error::SpeedCurve::Params speed_curve_;
  domain::error::Saturate<float>::Params current_limit_;  // max_current
};

}  // namespace achilles::domain::actuation
