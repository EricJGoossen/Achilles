// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The actuator demo: a four-wheeled robot (waypoint_robot.arow) that drives
// itself around a loop of waypoints. Everything control-related lives in
// this file -- the sim only ever sees torques through the actuators it
// hands out. The controller reads only the robot's own sensors: four wheel
// encoders, for each wheel's speed and the distance driven, and a
// gyroscope, for the heading; its pose is dead reckoned from those, after
// standing still for kCalibrationTime to calibrate out the gyroscope's bias.
//
// Usage: waypoint_robot <waypoint_robot.arow> <sim_config.yaml> [--headless]
//                  [--seconds N]
// (scripts/run-waypoint-robot.sh passes this folder's files). Run in real time,
// with the display built (ACHILLES_WITH_DISPLAY), it opens a window each for
// the loop from above (waypoint_robot_camera.arow), the wheels' torques and
// encoder speeds, and the chassis's true pose; closing them stops the run.
// Headless runs print the robot's true and estimated pose once per simulated
// second instead.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <span>
#include <string>
#include <string_view>

#include "../shared/flying_camera.hpp"
#include "../shared/real_time.hpp"
#include "algorithms/sim_types.hpp"
#include "display/renderer.hpp"
#include "display/views/reading_view.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/gyroscope.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/simulation.hpp"

namespace {

using achilles::algorithms::ScalarOperationT;
using achilles::domain::sensing::Encoder;
using achilles::domain::sensing::Gyroscope;
using achilles::interface::AngularActuator;
using achilles::interface::SensorHandle;
using achilles::interface::Simulation;
namespace truth = achilles::interface::truth;

// Geometry, matching shared/robots/wheeled_robot.arow.
constexpr float kWheelRadius = 0.1F;  // m
constexpr float kHalfTrack = 0.27F;   // m, axle center to each side's wheels

// Controller tuning.
constexpr float kCalibrationTime = 1.0F;   // s standing still at the start
constexpr float kCruiseSpeed = 0.8F;       // m/s along the path
constexpr float kTurnGain = 2.5F;          // rad/s of yaw rate per rad of error
constexpr float kMaxYawRate = 2.0F;        // rad/s
constexpr float kWaypointRadius = 0.3F;    // m: close enough to move on
constexpr float kWheelTorqueLimit = 3.0F;  // N*m per wheel
constexpr float kSpeedGain = 0.6F;         // N*m per rad/s of speed error
constexpr float kSpeedIntegralGain = 2.0F;  // N*m per rad of speed error

constexpr ScalarOperationT kDt = 0.004F;  // s per tick

// A figure-eight-ish loop on the ground plane, as (x, z) points.
constexpr std::array<std::array<float, 2>, 8> kWaypoints = {{
    {0.0F, 1.5F},
    {1.2F, 2.6F},
    {2.4F, 1.5F},
    {1.2F, 0.4F},
    {0.0F, 1.5F},
    {-1.2F, 2.6F},
    {-2.4F, 1.5F},
    {-1.2F, 0.4F},
}};

// A wheel's speed controller: drives its wheel toward a target speed with a PI
// loop on its encoder's velocity, limited to what the motor can deliver,
// through the actuator the sim hands out.
// Example: WheelMotor wheel = AttachWheel(sim, "left_front");
class WheelMotor {
 public:
  // A controller over a wheel's motor and encoder.
  //
  // motor: the wheel's torque actuator.
  // encoder: its encoder.
  // Example: WheelMotor wheel(sim.Actuator<truth::Torque>("m"), encoder);
  WheelMotor(AngularActuator motor, SensorHandle<Encoder> encoder)
      : motor_(motor), encoder_(encoder) {}

  // Reads the encoder; call once per tick, before Drive, Speed and Angle.
  //
  // Example: wheel.Sense();
  void Sense() { reading_ = encoder_.Read().value; }

  // The wheel's spin rate about its axle, in rad/s, as last sensed.
  float Speed() const { return reading_.velocity; }

  // The wheel's turn about its axle so far, in rad, as last sensed.
  float Angle() const { return reading_.position; }

  // One control tick: torque toward `target_speed`, from the last Sense().
  // Integrates only while unsaturated, so a long stall doesn't wind up a
  // huge correction.
  //
  // target_speed: in rad/s.
  // dt: the tick's length, in s.
  // Example: wheel.Drive(left, dt);
  void Drive(float target_speed, float dt) {
    float error = target_speed - reading_.velocity;
    float torque = (kSpeedGain * error) + (kSpeedIntegralGain * integral_);
    if (std::abs(torque) < kWheelTorqueLimit) {
      integral_ += error * dt;
    }
    motor_.Apply(std::clamp(torque, -kWheelTorqueLimit, kWheelTorqueLimit));
  }

 private:
  AngularActuator motor_;                              // the wheel's torque
  SensorHandle<Encoder> encoder_;                      // the wheel's turn
  achilles::domain::sensing::EncoderReading reading_;  // the last Sense()
  float integral_ = 0.0F;                              // rad of speed error
};

// The chassis's pose on the ground plane.
// Example: const Pose& pose = odometry.Estimate();
struct Pose {
  float x;        // m
  float z;        // m
  float heading;  // rad, yaw about +y; 0 faces +z
};

// Where the chassis really is, from its world transform: its forward (local
// +z) projected onto the plane. For the printout only; the controller never
// sees it.
//
// sensor: the chassis's world transform sensor.
// Returns: the pose.
// Example: Pose truth = TruePose(chassis);
Pose TruePose(const SensorHandle<truth::WorldTransform>& sensor) {
  auto world = sensor.Read().value;
  const auto& q = world.Rotation();
  // The chassis's local +z (its forward) in the world: R * z.
  float forward_x = 2.0F * ((q.X() * q.Z()) + (q.W() * q.Y()));
  float forward_z = 1.0F - (2.0F * ((q.X() * q.X()) + (q.Y() * q.Y())));
  return {
      world.Translation().X(),
      world.Translation().Z(),
      std::atan2(forward_x, forward_z)
  };
}

// An angle wrapped into [-pi, pi].
//
// angle: in rad.
// Returns: the wrapped angle, in rad.
// Example: float error = WrapAngle(bearing - pose.heading);
float WrapAngle(float angle) {
  constexpr float kPi = std::numbers::pi_v<float>;
  while (angle > kPi) {
    angle -= 2.0F * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0F * kPi;
  }
  return angle;
}

// Dead reckoning: heading from the gyroscope's yaw rate, distance from the
// wheels' mean turn. The gyroscope's bias is the mean of its readings over the
// first kCalibrationTime, while the robot stands still.
// Example: odometry.Update(time, yaw_rate, wheel_angle, dt);
class Odometry {
 public:
  // Odometry from the origin, facing +z, uncalibrated.
  //
  // Example: Odometry odometry;
  Odometry() = default;

  // Whether the gyroscope's bias is known yet.
  bool Calibrated() const { return calibrated_; }

  // The pose estimate.
  const Pose& Estimate() const { return pose_; }

  // One tick: while calibrating, averages the bias; after, moves the estimate
  // by the wheels' turn along the mid-tick heading.
  //
  // time: sim time, in s.
  // yaw_rate: the gyroscope's reading about +y, in rad/s.
  // wheel_angle: the wheels' mean turn, in rad.
  // dt: the tick's length, in s.
  // Example: odometry.Update(time, gyroscope.Read().value.Y(), angle, dt);
  void Update(float time, float yaw_rate, float wheel_angle, float dt) {
    if (!calibrated_) {
      bias_sum_ += yaw_rate;
      ++bias_samples_;
      last_wheel_angle_ = wheel_angle;
      if (time >= kCalibrationTime) {
        bias_ = bias_sum_ / static_cast<float>(bias_samples_);
        calibrated_ = true;
      }
      return;
    }
    float turn = (yaw_rate - bias_) * dt;
    float distance = (wheel_angle - last_wheel_angle_) * kWheelRadius;
    last_wheel_angle_ = wheel_angle;
    float mid_heading = pose_.heading + (turn / 2);
    pose_.x += distance * std::sin(mid_heading);
    pose_.z += distance * std::cos(mid_heading);
    pose_.heading = WrapAngle(pose_.heading + turn);
  }

 private:
  Pose pose_{0.0F, 0.0F, 0.0F};    // the estimate
  bool calibrated_ = false;        // whether bias_ is known
  float bias_ = 0.0F;              // the gyroscope's bias, rad/s
  float bias_sum_ = 0.0F;          // rad/s, summed while calibrating
  int bias_samples_ = 0;           // readings summed
  float last_wheel_angle_ = 0.0F;  // rad, at the last Update
};

// Steers toward the current waypoint and moves on once it's reached: aims the
// heading at it, slowing while the heading is far off so the robot turns
// instead of swinging wide.
// Example: WaypointFollower::Command command = follower.Update(pose);
class WaypointFollower {
 public:
  // What to drive at.
  // Example: DriveWheels(wheels, follower.Update(pose), dt);
  struct Command {
    float speed;     // m/s forward
    float yaw_rate;  // rad/s about +y
  };

  // The command toward the current waypoint, moving on to the next once within
  // kWaypointRadius.
  //
  // pose: the chassis's pose.
  // Returns: the command.
  // Example: auto command = follower.Update(ChassisPose(chassis));
  Command Update(const Pose& pose) {
    const auto& target = kWaypoints[next_];
    float dx = target[0] - pose.x;
    float dz = target[1] - pose.z;
    if (std::hypot(dx, dz) < kWaypointRadius) {
      next_ = (next_ + 1) % kWaypoints.size();
      ++reached_;
      return Update(pose);
    }
    float error = WrapAngle(std::atan2(dx, dz) - pose.heading);
    float speed = kCruiseSpeed * std::max(0.0F, std::cos(error));
    float yaw_rate = std::clamp(kTurnGain * error, -kMaxYawRate, kMaxYawRate);
    return {speed, yaw_rate};
  }

  // How many waypoints it has reached.
  std::size_t Reached() const { return reached_; }

 private:
  std::size_t next_ = 0;     // the waypoint being steered to
  std::size_t reached_ = 0;  // waypoints reached so far
};

// The robot's four wheels' controllers.
// Example: Wheels wheels{AttachWheel(sim, "left_front"), ...};
struct Wheels {
  WheelMotor left_front;   // front left
  WheelMotor left_rear;    // rear left
  WheelMotor right_front;  // front right
  WheelMotor right_rear;   // rear right
};

// A wheel's controller, over its `_motor` actuator and `_encoder` sensor.
//
// sim: the sim.
// name: the wheel's name prefix.
// Returns: the controller.
// Example: WheelMotor wheel = AttachWheel(sim, "left_front");
WheelMotor AttachWheel(const Simulation& sim, const std::string& name) {
  return {
      sim.Actuator<truth::Torque>(name + "_motor"),
      sim.Sensor<Encoder>(name + "_encoder")
  };
}

// Skid steering: a yaw rate w about +y moves a wheel at lateral offset x
// backward by w x, so each side gets v -/+ w kHalfTrack. Rolling without
// slip, a wheel spinning at +s about its axle moves forward at
// s kWheelRadius.
//
// wheels: the four wheels.
// command: the speed and yaw rate to drive at.
// dt: the tick's length, in s.
// Example: DriveWheels(wheels, follower.Update(pose), kDt);
void DriveWheels(
    Wheels& wheels, const WaypointFollower::Command& command, float dt
) {
  float left = (command.speed - (command.yaw_rate * kHalfTrack)) / kWheelRadius;
  float right =
      (command.speed + (command.yaw_rate * kHalfTrack)) / kWheelRadius;
  for (WheelMotor* wheel : {&wheels.left_front, &wheels.left_rear}) {
    wheel->Drive(left, dt);
  }
  for (WheelMotor* wheel : {&wheels.right_front, &wheels.right_rear}) {
    wheel->Drive(right, dt);
  }
}

// The command line, as ParseArgs reads it.
// Example: Args args; if (!ParseArgs(argc, argv, args)) { return 1; }
struct Args {
  std::string arow_path;    // the scene
  std::string config_path;  // the sim config
  bool headless = false;    // print instead of opening windows
  float seconds = 0.0F;     // s to run; 0: until stopped
};

// Reads the command line (the usage line above); a headless run with no
// --seconds gets a default.
//
// argc: the argument count.
// argv: the arguments.
// args: (out) what they say.
// Returns: false for a malformed command line.
// Example: if (!ParseArgs(argc, argv, args)) { return 1; }
bool ParseArgs(int argc, char** argv, Args& args) {
  std::span<char*> argv_span(argv, static_cast<std::size_t>(argc));
  if (argv_span.size() < 3) {
    return false;
  }
  args.arow_path = argv_span[1];
  args.config_path = argv_span[2];
  for (std::size_t i = 3; i < argv_span.size(); ++i) {
    std::string_view arg = argv_span[i];
    if (arg == "--headless") {
      args.headless = true;
    } else if (arg == "--seconds" && i + 1 < argv_span.size()) {
      args.seconds = std::strtof(argv_span[++i], nullptr);
    } else {
      return false;
    }
  }
  if (args.headless && args.seconds <= 0.0F) {
    args.seconds = 30.0F;
  }
  return true;
}

}  // namespace

// Drives the robot around its loop in real time, with its windows, or headless
// for args.seconds, printing its pose once per simulated second.
//
// args: the command line.
// Returns: the exit code.
// Example: return Run(args);
int Run(const Args& args) {
  Simulation sim;
  sim.LoadArowFile(args.arow_path);
  sim.LoadConfigFile(args.config_path);
  sim.Init();
  // Semi-implicit Euler: the integrator with collision.
  sim.SetIntegrator(Simulation::Integrator::kSemiImplicitEuler);

  // The true pose, for the printout only.
  const auto chassis = sim.Sensor<truth::WorldTransform>("chassis_pose");
  const auto gyroscope = sim.Sensor<Gyroscope>("gyroscope");
  Odometry odometry;
  Wheels wheels{
      AttachWheel(sim, "left_front"),
      AttachWheel(sim, "left_rear"),
      AttachWheel(sim, "right_front"),
      AttachWheel(sim, "right_rear"),
  };
  WaypointFollower follower;

  // One control tick per physics tick: read the sensors as the last Step
  // left them, update the pose estimate, command the wheels, step. The
  // actuators' torque applies to exactly the Step that follows. Until the
  // gyroscope is calibrated, the wheels are held still.
  float sim_time = 0.0F;
  float next_report = 0.0F;
  auto tick = [&] {
    float wheel_angle = 0.0F;
    for (WheelMotor* wheel :
         {&wheels.left_front,
          &wheels.left_rear,
          &wheels.right_front,
          &wheels.right_rear}) {
      wheel->Sense();
      wheel_angle += wheel->Angle() / 4.0F;
    }
    odometry.Update(sim_time, gyroscope.Read().value.Y(), wheel_angle, kDt);
    WaypointFollower::Command command{0.0F, 0.0F};
    if (odometry.Calibrated()) {
      command = follower.Update(odometry.Estimate());
    }
    DriveWheels(wheels, command, kDt);
    sim.Step(kDt);
    sim_time += kDt;
    if (args.headless && sim_time >= next_report) {
      const Pose truth = TruePose(chassis);
      const Pose& estimate = odometry.Estimate();
      constexpr float kDegrees = 180.0F / std::numbers::pi_v<float>;
      std::cout << std::fixed << std::setprecision(2) << "t=" << std::setw(5)
                << sim_time << "s  true x=" << std::setw(6) << truth.x
                << " z=" << std::setw(6) << truth.z
                << " heading=" << std::setw(7) << truth.heading * kDegrees
                << "  estimate x=" << std::setw(6) << estimate.x
                << " z=" << std::setw(6) << estimate.z
                << " heading=" << std::setw(7) << estimate.heading * kDegrees
                << "  waypoints=" << follower.Reached() << '\n';
      next_report += 1.0F;
    }
    return true;
  };

  if (args.headless) {
    while (sim_time < args.seconds) {
      if (!tick()) {
        return 1;
      }
    }
    return 0;
  }

  // Real time, with what the actuators do to the robot: the loop from above,
  // the torque each wheel's motor applied and the speed its encoder read
  // (each four on one plot), and where that truly put the chassis.
  achilles::examples::RunInRealTime(
      "Achilles: waypoint robot",
      kDt,
      [&](achilles::display::Renderer& renderer) {
        using achilles::display::ReadingView;
        using achilles::display::EffortChannel;
        using achilles::display::EncoderChannel;
        using achilles::display::PoseChannel;
        constexpr std::array<std::string_view, 4> kWheels = {
            "left front", "left rear", "right front", "right rear"
        };
        achilles::examples::AttachFlyingCamera(
            renderer, sim, "waypoint_robot_camera", "Overhead camera"
        );
        renderer.Attach(
            ReadingView<truth::Torque, 4>(
                {sim.Actuator<truth::Torque>("left_front_motor"),
                 sim.Actuator<truth::Torque>("left_rear_motor"),
                 sim.Actuator<truth::Torque>("right_front_motor"),
                 sim.Actuator<truth::Torque>("right_rear_motor")},
                {.channels = {EffortChannel::kEffort}, .names = kWheels}
            ),
            "Wheel torques"
        );
        renderer.Attach(
            ReadingView<Encoder, 4>(
                {sim.Sensor<Encoder>("left_front_encoder"),
                 sim.Sensor<Encoder>("left_rear_encoder"),
                 sim.Sensor<Encoder>("right_front_encoder"),
                 sim.Sensor<Encoder>("right_rear_encoder")},
                {.channels = {EncoderChannel::kVelocity}, .names = kWheels}
            ),
            "Wheel speeds"
        );
        // On the ground (+y up): where it is across it, and its heading.
        renderer.Attach(
            ReadingView<truth::WorldTransform>(
                sim.Sensor<truth::WorldTransform>("chassis_pose"),
                {.channels =
                     {PoseChannel::kX, PoseChannel::kZ, PoseChannel::kTurnY}}
            ),
            "Chassis pose"
        );
      },
      tick,
      [&] { return args.seconds > 0.0F && sim_time >= args.seconds; }
  );
  return 0;
}

// Parses the command line and runs, printing the usage or any error.
//
// argc: the argument count.
// argv: the arguments.
// Returns: 0, or 1 for bad usage or an error.
// Example: waypoint_robot scene.arow sim_config.yaml --headless
int main(int argc, char** argv) {
  Args args;
  if (!ParseArgs(argc, argv, args)) {
    std::cerr
        << "usage: waypoint_robot <waypoint_robot.arow> <sim_config.yaml> "
           "[--headless] [--seconds N]\n";
    return 1;
  }
  try {
    return Run(args);
  } catch (const std::exception& e) {
    std::cerr << "waypoint_robot: " << e.what() << '\n';
    return 1;
  }
}
