// The ball-on-plate demo: a plate (plate_rig.arow) on a two-axis pivot
// driven by two motors, and a ball (ball.arow) on it. The plate starts
// tipped steeply with the ball at rest on its high corner, and is held
// there for a moment while the ball rolls downhill; then the controller
// takes over, has to stop the ball before it runs off the far edge, bring
// it to the center, and finally roll it around a figure-8. A ball on a
// tilted plate rolls downhill, so the only way to keep it is to keep
// tipping the plate under it.
//
// What makes it hard is what makes a real one hard: the controller never
// sees the ball directly, only through a camera-like sensor (Camera) that
// reports its position 30 times a second, 50 ms late, with a little noise,
// and the plate can only tilt as fast as a hobby servo would let it
// (kTiltRateLimit). Its velocity estimate, differenced from those noisy,
// late samples, is what keeps the plate twitching.
//
// Everything control-related lives in this file -- the sim only ever sees
// torques through the actuators it hands out.
//
// Usage: ball_balance <ball_balance.arow> <sim_config.yaml> [--headless]
//                     [--seconds N] [--csv PATH]
// (scripts/run-ball-balance.sh passes this folder's files). Run in real
// time, with the display built (ACHILLES_WITH_DISPLAY), it opens a window
// each for the plate and ball (plate_camera.arow), the ball's true pose and
// the plate's tilt about each pivot; closing them stops the run. Headless
// runs print the ball's distance from its target and the plate's tilt every
// half simulated second instead; --csv also writes the
// ball's true and measured position, its target, and the plate's tilt
// every 10 ms, for plotting.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <span>
#include <string>
#include <string_view>

#include "../shared/flying_camera.hpp"
#include "../shared/real_time.hpp"
#include "algorithms/sim_types.hpp"
#include "display/renderer.hpp"
#include "display/views/reading_view.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/simulation.hpp"

namespace {

using achilles::algorithms::ScalarOperationT;
using achilles::interface::AngularActuator;
using achilles::interface::SensorHandle;
using achilles::interface::Simulation;
namespace truth = achilles::interface::truth;

constexpr float kPi = std::numbers::pi_v<float>;  // rad
constexpr float kRadToDeg = 180.0F / kPi;         // degrees per rad

// Geometry, matching plate_rig.arow and ball.arow.
constexpr float kBallRadius = 0.08F;  // m

// The start, set in plate_rig.arow and ball.arow: the plate tipped kStartTilt
// (about X, about Z) -- its -z, +x corner high -- with the ball at rest on it,
// near that corner. The plate is held there until kHoldTime, so the ball is
// already rolling fast toward the far corner when the controller takes
// over.
constexpr std::array<float, 2> kStartTilt = {0.12F, 0.09F};  // rad
constexpr float kHoldTime = 0.5F;                            // s

// The sensor: a camera looking down at the plate, reporting the ball's
// position on it every kSensorPeriod, kSensorLatency after it was taken,
// off by kSensorNoise (one standard deviation, each axis).
constexpr float kSensorPeriod = 1.0F / 30.0F;  // s
constexpr float kSensorLatency = 0.05F;        // s
constexpr float kSensorNoise = 0.002F;         // m
// How much of each new differenced velocity to blend in per sample -- a
// light low-pass, since differencing noisy positions amplifies the noise.
constexpr float kVelocitySmoothing = 0.5F;  // unitless, in (0, 1]

// Outer loop: the plate tilt that steers the ball toward its target. A
// ball rolling without slip on a plate tilted by theta accelerates at
// 5/7 g sin(theta) downhill, so the tilt for an acceleration a is about
// a / (5/7 g). The plate tilts for the acceleration its target is making
// (so a moving target isn't chased from behind), plus a PD on how far the
// ball is from it, which makes the ball a damped spring about the target:
// here about 4 rad/s, 0.7 damped -- about as stiff as the sensor's delay
// allows.
constexpr float kRollingAcceleration = 5.0F / 7.0F * 9.81F;  // m/s^2 per rad
constexpr float kBallGain = 1.3F;      // rad of tilt per m of error
constexpr float kBallRateGain = 0.6F;  // rad of tilt per m/s
constexpr float kMaxTilt = 0.25F;      // rad, about 14 degrees
// The fastest the commanded tilt may change, like a hobby servo's speed.
constexpr float kTiltRateLimit = 3.0F;  // rad/s

// Inner loop: each pivot's motor drives its angle to the commanded tilt,
// much faster (about 25 rad/s) than the ball moves, and stiff enough that
// the ball's own weight only bends it about a degree.
constexpr float kPivotGain = 25.0F;        // N*m per rad
constexpr float kPivotRateGain = 1.5F;     // N*m per rad/s
constexpr float kPivotTorqueLimit = 8.0F;  // N*m

// From kPathStart, the ball is steered around a figure-8, kPathSize (x, z)
// across each lobe, once per kPathPeriod -- easing up from nothing over
// kPathRampTime so the target never jumps. Until then, the plate's center.
constexpr float kPathStart = 3.0F;                          // s
constexpr float kPathRampTime = 1.0F;                       // s
constexpr std::array<float, 2> kPathSize = {0.12F, 0.08F};  // m
constexpr float kPathPeriod = 4.0F;                         // s

constexpr ScalarOperationT kDt = 0.004F;  // s per tick

// A point in the scene's axes, (x, y, z).
using Vec3 = std::array<float, 3>;

// Where the plate is steering its ball: position, velocity and acceleration
// on the plate, along x and z.
// Example: BallTarget target = Target(time);
struct BallTarget {
  float x = 0.0F;               // m
  float z = 0.0F;               // m
  float velocity_x = 0.0F;      // m/s
  float velocity_z = 0.0F;      // m/s
  float acceleration_x = 0.0F;  // m/s^2
  float acceleration_z = 0.0F;  // m/s^2
};

// The target at `time`: the center until kPathStart, then the figure-8
// x = a sin(wt), z = b sin(2wt). The feedforward ignores the ramp's own small
// rate of change.
//
// time: sim time, in s.
// Returns: the target.
// Example: wanted = OuterLoop(Target(measured_time_), Target(time));
BallTarget Target(float time) {
  if (time < kPathStart) {
    return {};
  }
  float t = time - kPathStart;
  float ramp = std::min(1.0F, t / kPathRampTime);
  float a = kPathSize[0] * ramp;
  float b = kPathSize[1] * ramp;
  float w = 2.0F * kPi / kPathPeriod;
  return {
      a * std::sin(w * t),
      b * std::sin(2.0F * w * t),
      a * w * std::cos(w * t),
      2.0F * b * w * std::cos(2.0F * w * t),
      -a * w * w * std::sin(w * t),
      -4.0F * b * w * w * std::sin(2.0F * w * t),
  };
}

// The camera: samples the ball's true position on the plate every
// kSensorPeriod, adds noise, and hands each sample over only once
// kSensorLatency has passed. Seeded, so every run sees the same noise.
// Example: camera.Observe(time, x, z); while (camera.Next(time, s)) { ... }
class Camera {
 public:
  // One sample of the ball's position.
  // Example: Camera::Sample sample{}; camera_.Next(time, sample);
  struct Sample {
    float ready_time;  // s, when it's handed over
    float x;           // m, noisy
    float z;           // m, noisy
  };

  // Takes a new sample at `time` if one is due.
  //
  // time: sim time, in s.
  // x: the ball's true x on the plate, in m.
  // z: its true z, in m.
  // Example: camera_.Observe(time, ball[0], ball[2]);
  void Observe(float time, float x, float z) {
    if (time < next_sample_) {
      return;
    }
    pending_.push_back(
        {time + kSensorLatency, x + noise_(rng_), z + noise_(rng_)}
    );
    next_sample_ += kSensorPeriod;
  }

  // The next sample ready by `time`, removed from the queue.
  //
  // time: sim time, in s.
  // sample: (out) the sample, if there is one.
  // Returns: whether one was ready.
  // Example: while (camera_.Next(time, sample)) { Measure(sample); }
  bool Next(float time, Sample& sample) {
    if (pending_.empty() || pending_.front().ready_time > time) {
      return false;
    }
    sample = pending_.front();
    pending_.pop_front();
    return true;
  }

 private:
  std::deque<Sample> pending_;  // taken, not yet handed over
  float next_sample_ = 0.0F;    // s, when the next is due
  std::mt19937 rng_{7};         // seeded, for the same noise every run
  std::normal_distribution<float> noise_{0.0F, kSensorNoise};  // m
};

// The plate: its sensors, its two pivot motors, the camera watching its ball,
// and the two loops.
// Example: Plate plate(sim); plate.Control(time);
class Plate {
 public:
  // A plate over the rig's pivot sensors and motors and the ball's pose.
  //
  // sim: the sim.
  // Example: Plate plate(sim);
  explicit Plate(const Simulation& sim)
      : gimbal_angle_(sim.Sensor<truth::JointPosition>("gimbal_angle")),
        gimbal_rate_(sim.Sensor<truth::JointVelocity>("gimbal_rate")),
        plate_angle_(sim.Sensor<truth::JointPosition>("plate_angle")),
        plate_rate_(sim.Sensor<truth::JointVelocity>("plate_rate")),
        plate_pose_(sim.Sensor<truth::WorldTransform>("plate_pose")),
        ball_pose_(sim.Sensor<truth::WorldTransform>("ball_pose")),
        tilt_x_(sim.Actuator<truth::Torque>("gimbal_motor")),
        tilt_z_(sim.Actuator<truth::Torque>("plate_motor")) {}

  // The ball's center relative to the plate's pivot, in the scene's axes. Close
  // enough to the plate's own axes at these tilts.
  //
  // Returns: (x, y, z), in m.
  // Example: Vec3 ball = BallOnPlate();
  Vec3 BallOnPlate() const {
    auto ball = ball_pose_.Read().value;
    auto pivot = plate_pose_.Read().value.Translation();
    // The ball's frame is at its bottom; its center is r along the frame's
    // own +y, R * (0, r, 0), wherever rolling has turned it.
    const auto& q = ball.Rotation();
    float up_x = 2.0F * ((q.X() * q.Y()) - (q.W() * q.Z()));
    float up_y = 1.0F - (2.0F * ((q.X() * q.X()) + (q.Z() * q.Z())));
    float up_z = 2.0F * ((q.Y() * q.Z()) + (q.W() * q.X()));
    // Then from world axes back to the scene's own (ball_balance.arow's
    // world joint turned its +y to the world's +z): world (x, y, z) is
    // scene (x, z, -y).
    float x = ball.Translation().X() + (kBallRadius * up_x) - pivot.X();
    float y = ball.Translation().Y() + (kBallRadius * up_y) - pivot.Y();
    float z = ball.Translation().Z() + (kBallRadius * up_z) - pivot.Z();
    return {x, z, -y};
  }

  // What the camera last reported: (x, z), in m.
  std::array<float, 2> Measured() const { return {measured_x_, measured_z_}; }

  // The two pivots' angles.
  //
  // Returns: (about X, about Z), in rad.
  // Example: auto [tilt_x, tilt_z] = plate.Tilts();
  std::array<float, 2> Tilts() const {
    return {
        PivotAngle(gimbal_angle_, kXAxis), PivotAngle(plate_angle_, kZAxis)
    };
  }

  // One control tick: lets the camera look, updates the outer loop on each
  // sample it hands over, slews the commanded tilt toward what the outer loop
  // wants, and drives the pivots to it. Until kHoldTime, holds kStartTilt.
  //
  // time: sim time, in s.
  // Example: plate.Control(time);
  void Control(float time) {
    Vec3 ball = BallOnPlate();
    camera_.Observe(time, ball[0], ball[2]);
    Camera::Sample sample{};
    while (camera_.Next(time, sample)) {
      Measure(sample);
    }

    std::array<float, 2> wanted = kStartTilt;
    if (time >= kHoldTime) {
      wanted = OuterLoop(Target(measured_time_), Target(time));
    }
    float step = kTiltRateLimit * kDt;
    for (std::size_t axis = 0; axis < 2; ++axis) {
      command_[axis] += std::clamp(wanted[axis] - command_[axis], -step, step);
    }
    Drive(tilt_x_, gimbal_angle_, gimbal_rate_, command_[0], kXAxis);
    Drive(tilt_z_, plate_angle_, plate_rate_, command_[1], kZAxis);
  }

 private:
  using Angle = SensorHandle<truth::JointPosition>;  // a pivot's angle
  using Rate = SensorHandle<truth::JointVelocity>;   // a pivot's rate
  using Pose = SensorHandle<truth::WorldTransform>;  // a body's pose
  // Which pivot: about X or about Z.
  enum Axis : std::uint8_t { kXAxis, kZAxis };

  // Folds one camera sample into the position and velocity estimate.
  //
  // sample: the sample.
  // Example: Measure(sample);
  void Measure(const Camera::Sample& sample) {
    if (has_measurement_) {
      velocity_x_ += kVelocitySmoothing *
                     (((sample.x - measured_x_) / kSensorPeriod) - velocity_x_);
      velocity_z_ += kVelocitySmoothing *
                     (((sample.z - measured_z_) / kSensorPeriod) - velocity_z_);
    }
    measured_time_ = sample.ready_time - kSensorLatency;
    measured_x_ = sample.x;
    measured_z_ = sample.z;
    has_measurement_ = true;
  }

  // The tilt that steers the measured ball toward its target. The measurement
  // is of the past, so it's compared with `seen`, the target then; only the
  // feedforward uses `now`. Positive tilt about +X rolls the ball toward +z;
  // about +Z, toward -x.
  //
  // seen: the target when the sample was taken.
  // now: the target now.
  // Returns: (about X, about Z), in rad, clamped to kMaxTilt.
  // Example: wanted = OuterLoop(Target(measured_time_), Target(time));
  std::array<float, 2> OuterLoop(const BallTarget& seen, const BallTarget& now)
      const {
    if (!has_measurement_) {
      return {0.0F, 0.0F};
    }
    float tilt_x = (now.acceleration_z / kRollingAcceleration) -
                   (kBallGain * (measured_z_ - seen.z)) -
                   (kBallRateGain * (velocity_z_ - seen.velocity_z));
    float tilt_z = -(now.acceleration_x / kRollingAcceleration) +
                   (kBallGain * (measured_x_ - seen.x)) +
                   (kBallRateGain * (velocity_x_ - seen.velocity_x));
    return {
        std::clamp(tilt_x, -kMaxTilt, kMaxTilt),
        std::clamp(tilt_z, -kMaxTilt, kMaxTilt)
    };
  }

  // A pivot joint's angle about its one axis: a rotation by a about one axis is
  // the quaternion (cos a/2, sin a/2 axis).
  //
  // sensor: the pivot's position sensor.
  // axis: its axis.
  // Returns: the angle, in rad.
  // Example: float angle = PivotAngle(gimbal_angle_, kXAxis);
  static float PivotAngle(const Angle& sensor, Axis axis) {
    const auto pose = sensor.Read().value;
    const auto& q = pose.Rotation();
    return 2.0F * std::atan2(axis == kXAxis ? q.X() : q.Z(), q.W());
  }

  // A pivot's motor: PD from its joint's angle to `target`, clamped.
  //
  // motor: the pivot's motor.
  // angle_sensor: its position sensor.
  // rate_sensor: its velocity sensor.
  // target: the commanded angle, in rad.
  // axis: its axis.
  // Example: Drive(tilt_x_, gimbal_angle_, gimbal_rate_, command_[0], kXAxis);
  static void Drive(
      const AngularActuator& motor,
      const Angle& angle_sensor,
      const Rate& rate_sensor,
      float target,
      Axis axis
  ) {
    // A joint velocity holds generalized velocities, one per column of the
    // joint's motion subspace -- so a one-axis pivot's rate is always the
    // first, whichever axis it turns about.
    float angle_rate = rate_sensor.Read().value.Angular().X();
    float angle = PivotAngle(angle_sensor, axis);
    float torque =
        (kPivotGain * (target - angle)) - (kPivotRateGain * angle_rate);
    motor.Apply(std::clamp(torque, -kPivotTorqueLimit, kPivotTorqueLimit));
  }

  Angle gimbal_angle_;                         // the X pivot's angle
  Rate gimbal_rate_;                           // the X pivot's rate
  Angle plate_angle_;                          // the Z pivot's angle
  Rate plate_rate_;                            // the Z pivot's rate
  Pose plate_pose_;                            // the plate's pivot
  Pose ball_pose_;                             // the ball, for the camera only
  AngularActuator tilt_x_;                     // the X pivot's motor
  AngularActuator tilt_z_;                     // the Z pivot's motor
  Camera camera_;                              // the ball's only measurement
  std::array<float, 2> command_ = kStartTilt;  // rad, slewed
  bool has_measurement_ = false;               // whether a sample has come in
  float measured_x_ = 0.0F;                    // m
  float measured_z_ = 0.0F;                    // m
  float measured_time_ = 0.0F;  // s, when the last sample was taken
  float velocity_x_ = 0.0F;     // m/s, smoothed
  float velocity_z_ = 0.0F;     // m/s, smoothed
};

// The command line, as ParseArgs reads it.
// Example: Args args; if (!ParseArgs(argc, argv, args)) { return 1; }
struct Args {
  std::string arow_path;    // the scene
  std::string config_path;  // the sim config
  std::string csv_path;     // the log, or empty for none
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
    } else if (arg == "--csv" && i + 1 < argv_span.size()) {
      args.csv_path = argv_span[++i];
    } else {
      return false;
    }
  }
  if (args.headless && args.seconds <= 0.0F) {
    args.seconds = 15.0F;
  }
  return true;
}

}  // namespace

// Balances the ball in real time, with its windows, or headless for
// args.seconds, printing the ball's distance from its target and the plate's
// tilt; with args.csv_path, also logs every 10 ms.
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

  Plate plate(sim);

  std::ofstream csv;
  if (!args.csv_path.empty()) {
    csv.open(args.csv_path);
    csv << "t,x,z,measured_x,measured_z,target_x,target_z,tilt_x,tilt_z\n";
  }

  // One control tick per physics tick: read the state the last Step left,
  // command the pivots, step. The actuators' torque applies to exactly the
  // Step that follows.
  float sim_time = 0.0F;
  float next_report = 0.0F;
  float next_sample = 0.0F;
  auto tick = [&] {
    plate.Control(sim_time);
    if (csv.is_open() && sim_time >= next_sample) {
      Vec3 ball = plate.BallOnPlate();
      auto measured = plate.Measured();
      BallTarget target = Target(sim_time);
      auto tilts = plate.Tilts();
      csv << sim_time << ',' << ball[0] << ',' << ball[2] << ',' << measured[0]
          << ',' << measured[1] << ',' << target.x << ',' << target.z << ','
          << tilts[0] << ',' << tilts[1] << '\n';
      next_sample += 0.01F;
    }
    if (args.headless && sim_time >= next_report) {
      Vec3 ball = plate.BallOnPlate();
      BallTarget target = Target(sim_time);
      auto tilts = plate.Tilts();
      std::cout << std::fixed << std::setprecision(1) << "t=" << std::setw(5)
                << sim_time << "s  ball (cm): " << std::setw(6)
                << 100.0F * ball[0] << std::setw(6) << 100.0F * ball[2]
                << "  off target: " << std::setw(5)
                << 100.0F * std::hypot(ball[0] - target.x, ball[2] - target.z)
                << "  tilt (deg): " << std::setw(6) << kRadToDeg * tilts[0]
                << std::setw(6) << kRadToDeg * tilts[1] << '\n';
      next_report += 0.5F;
    }
    sim.Step(kDt);
    sim_time += kDt;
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

  // Real time, with the plate and ball from in front, where the ball truly is,
  // and the plate's tilt about each pivot.
  achilles::examples::RunInRealTime(
      "Achilles: ball balance",
      kDt,
      [&](achilles::display::Renderer& renderer) {
        using achilles::display::ReadingView;
        using achilles::display::PoseChannel;
        achilles::examples::AttachFlyingCamera(
            renderer, sim, "plate_camera", "Plate camera"
        );
        // Where the ball truly is across the plate (the world is z-up).
        renderer.Attach(
            ReadingView<truth::WorldTransform>(
                sim.Sensor<truth::WorldTransform>("ball_pose"),
                {.channels = {PoseChannel::kX, PoseChannel::kY}}
            ),
            "Ball position"
        );
        // What the controller does about it: each pivot's tilt.
        renderer.Attach(
            ReadingView<truth::JointPosition>(
                sim.Sensor<truth::JointPosition>("gimbal_angle"),
                {.channels = {PoseChannel::kTurnX}}
            ),
            "Gimbal tilt"
        );
        renderer.Attach(
            ReadingView<truth::JointPosition>(
                sim.Sensor<truth::JointPosition>("plate_angle"),
                {.channels = {PoseChannel::kTurnZ}}
            ),
            "Plate tilt"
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
// Example: ball_balance scene.arow sim_config.yaml --headless
int main(int argc, char** argv) {
  Args args;
  if (!ParseArgs(argc, argv, args)) {
    std::cerr << "usage: ball_balance <ball_balance.arow> <sim_config.yaml> "
                 "[--headless] [--seconds N] [--csv PATH]\n";
    return 1;
  }
  try {
    return Run(args);
  } catch (const std::exception& e) {
    std::cerr << "ball_balance: " << e.what() << '\n';
    return 1;
  }
}
