// A DC motor and its driver.

#pragma once

#include <algorithm>
#include <cassert>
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

// What a motor's driver is told, held until the next command.
struct DcMotorCommand {
  enum class Mode : std::uint8_t { kCurrent, kVoltage };

  static DcMotorCommand Current(float amps) { return {Mode::kCurrent, amps}; }
  static DcMotorCommand Voltage(float volts) { return {Mode::kVoltage, volts}; }

  Mode mode = Mode::kCurrent;
  float value = 0.0F;
};

struct DcMotorState {
  domain::error::SpeedCurve::State speed_curve;
  domain::error::Saturate<float>::State current_limit;
  domain::error::LossModel::State losses;
  domain::error::ErrorModel<float>::State error;
};

// One update: the torque the joint got, and what a controller's current
// feedback reports.
struct DcMotorOutput {
  float effort = 0.0F;   // N*m, at the joint
  float current = 0.0F;  // A, in the winding
};

// A DC motor driving its joint through a gearbox: a brushed motor, or a
// brushless one behind a driver whose current loop makes it behave like one.
//
// What's the motor's own is how a command becomes a current: a current command
// is tracked instantly, and a voltage command sets the current through the
// winding resistance, less the back-EMF. Kt turns the current into rotor torque
// and the gear ratio carries it to the joint. Everything else is an effect: the
// speed curve the bus voltage allows, the driver's current limit, the
// mechanism's losses, and any error on the torque the joint gets.
//
// Every constant is at the rotor, as datasheets give them. `gear_ratio` is
// output turns per rotor turn, so 19:1 is 1/19: the joint turns gear_ratio
// times as fast and gets 1/gear_ratio times the torque.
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

  static constexpr EffortKind kEffort = EffortKind::kAngular;
  static constexpr std::string_view kListName = "dc_motor";

  struct Params {
    float torque_constant = 0.0F;    // Kt, N*m per A
    float back_emf_constant = 0.0F;  // Ke, V per rad/s
    float resistance = 1.0F;         // ohm, phase to phase
    float bus_voltage = 0.0F;        // V
    float max_current = 0.0F;        // A, the driver's limit
    float gear_ratio = 1.0F;         // output turns per rotor turn
    domain::error::LossModel::Params losses;
    ErrorModel::Params error;
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::Setting{"torque_constant", &Params::torque_constant},
      setting::Setting{"back_emf_constant", &Params::back_emf_constant},
      setting::Setting{"resistance", &Params::resistance},
      setting::Setting{"bus_voltage", &Params::bus_voltage},
      setting::Setting{"max_current", &Params::max_current},
      setting::Setting{"gear_ratio", &Params::gear_ratio},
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
  // isn't, a gearbox efficiency outside (0, 1], or a negative loss -- or
  // nothing.
  static std::optional<std::string> WhyInvalid(const Params& params) {
    const auto& losses = params.losses;
    if (params.torque_constant <= 0.0F || params.bus_voltage <= 0.0F ||
        params.max_current <= 0.0F || params.resistance <= 0.0F ||
        params.gear_ratio <= 0.0F || losses.coulomb.smoothing <= 0.0F) {
      return "DcMotor: torque_constant, bus_voltage, max_current, resistance, "
             "gear_ratio and coulomb_smoothing must be positive.";
    }
    if (losses.transmission.efficiency <= 0.0F ||
        losses.transmission.efficiency > 1.0F) {
      return "DcMotor: gearbox_efficiency must be in (0, 1].";
    }
    if (params.back_emf_constant < 0.0F || losses.viscous.coefficient < 0.0F ||
        losses.coulomb.level < 0.0F) {
      return "DcMotor: back_emf_constant, viscous_friction and "
             "coulomb_friction "
             "must not be negative.";
    }
    return std::nullopt;
  }

  DcMotor() = default;
  // Throws std::invalid_argument for a motor that can't turn or whose math has
  // no answer: a torque constant, bus voltage, current limit, resistance, gear
  // ratio or Coulomb smoothing that isn't positive, an efficiency outside
  // (0, 1], or a negative back-EMF constant or friction.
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

 private:
  Params params_;
  domain::error::SpeedCurve::Params speed_curve_;
  domain::error::Saturate<float>::Params current_limit_;
};

}  // namespace achilles::domain::actuation
