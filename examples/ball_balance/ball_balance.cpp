// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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
// sees the ball directly, only through the plate camera's images
// (plate_camera.arow), 30 a second and a frame late, which BallTracker
// finds the ball in; it feels its pivots only through their encoders; and
// the plate can only tilt as fast as a hobby servo would let it
// (kTiltRateLimit). Its velocity estimate, differenced from those late,
// pixel-quantized sightings, is what keeps the plate twitching.
//
// Everything control-related lives in this file -- the sim only ever sees
// torques through the actuators it hands out.
//
// Usage: ball_balance <ball_balance.arow> <sim_config.yaml> [--headless]
//                     [--seconds N] [--csv PATH]
// (scripts/run-ball-balance.sh passes this folder's files). Run in real
// time, with the display built (ACHILLES_WITH_DISPLAY), it opens a window
// each for the plate and ball (plate_camera.arow), the ball's true pose and
// each pivot's encoder; closing them stops the run. Headless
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
#include <exception>
#include <fstream>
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
#include "domain/math/vector3.hpp"
#include "domain/sensing/camera.hpp"
#include "domain/sensing/encoder.hpp"
#include "interface/attachment_handle.hpp"
#include "interface/simulation.hpp"

namespace {

using achilles::algorithms::ScalarOperationT;
using achilles::domain::sensing::Camera;
using achilles::domain::sensing::Encoder;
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

// The plate's pivot, fixed in the world: plate_rig.arow's gimbal, 0.5 m up
// its post.
constexpr std::array<float, 3> kPivot = {0.0F, 0.0F, 0.5F};  // m, world axes

// The ball tracker: a pixel is the ball's (ball.arow's orange) when its red
// beats its blue by kBallRedOverBlue, and a frame finds the ball when at
// least kMinBallPixels are. The mean depth over a sphere's visible disk is
// 2/3 of its radius nearer than its center.
constexpr int kBallRedOverBlue = 60;                         // of 255
constexpr std::size_t kMinBallPixels = 20;                   // px
constexpr float kDepthToCenter = 2.0F / 3.0F * kBallRadius;  // m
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
// A point or direction in the world, as the sensors give them.
using Vector3 = achilles::domain::math::Vector3<float>;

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

// Finds the ball in the plate camera's images (plate_camera.arow): the
// centroid and mean depth of its orange pixels, cast back through the
// pinhole into the world, then moved from the seen surface to the ball's
// center. One sample per new image, at the time the image was taken: the
// camera's pipelining makes each one a frame late.
// Example: BallTracker::Sample s; if (tracker.Next(s)) { Measure(s); }
class BallTracker {
 public:
  // One sighting of the ball.
  // Example: BallTracker::Sample sample{}; tracker.Next(sample);
  struct Sample {
    float time;  // s, when the image was taken
    float x;     // m, from the pivot along the scene's x
    float z;     // m, from the pivot along the scene's z
  };

  // A tracker over the plate camera.
  //
  // camera: the camera's handle.
  // Example: BallTracker tracker(sim.Sensor<Camera>("plate_camera"));
  explicit BallTracker(SensorHandle<Camera> camera) : camera_(camera) {}

  // The ball in the camera's newest image, if it has one not yet looked at
  // and the ball is in it.
  //
  // sample: (out) where the ball was, if found.
  // Returns: whether there's a new sighting.
  // Example: while (tracker_.Next(sample)) { Measure(sample); }
  bool Next(Sample& sample) {
    const auto frame = camera_.Read().value;
    if (frame.width == 0 || frame.capture_time == last_capture_) {
      return false;
    }
    last_capture_ = frame.capture_time;
    const auto& image = camera_.State().images[frame.image];
    double sum_u = 0.0;
    double sum_v = 0.0;
    double sum_depth = 0.0;
    std::size_t count = 0;
    for (std::uint32_t row = 0; row < frame.height; ++row) {
      for (std::uint32_t col = 0; col < frame.width; ++col) {
        const std::size_t pixel = (std::size_t{row} * frame.width) + col;
        const int red = image.rgb[3 * pixel];
        const int blue = image.rgb[(3 * pixel) + 2];
        const float depth = image.depth[pixel];
        if (red - blue > kBallRedOverBlue && std::isfinite(depth)) {
          sum_u += (col + 0.5) / frame.width;
          sum_v += (row + 0.5) / frame.height;
          sum_depth += depth;
          ++count;
        }
      }
    }
    if (count < kMinBallPixels) {
      return false;
    }
    const auto n = static_cast<double>(count);
    const auto u = static_cast<float>(sum_u / n);
    const auto v = static_cast<float>(sum_v / n);
    const auto depth = static_cast<float>(sum_depth / n);
    // The pinhole's inverse (Camera::ImagePoint): sensor x forward, y left,
    // z up, u and v from the image's top-left corner.
    const auto& params = camera_.Config().GetParams();
    const float focal_x = 1.0F / std::tan(0.5F * params.horizontal_fov);
    const float focal_y = focal_x * static_cast<float>(frame.width) /
                          static_cast<float>(frame.height);
    const Vector3 in_camera(
        depth,
        (1.0F - (2.0F * u)) * depth / focal_x,
        (1.0F - (2.0F * v)) * depth / focal_y
    );
    const auto& world_from_camera = frame.world_from_camera;
    const Vector3 ray = world_from_camera.Rotation().Rotate(in_camera);
    const Vector3 center = world_from_camera.Translation() + ray +
                           (ray.Normalize() * kDepthToCenter);
    // World (x, y, z) is the scene's (x, z, -y).
    sample = {
        static_cast<float>(frame.capture_time),
        center.X() - kPivot[0],
        -(center.Y() - kPivot[1])
    };
    return true;
  }

 private:
  SensorHandle<Camera> camera_;  // the plate camera
  double last_capture_ = -1.0;   // s, the last image looked at
};

// The ball's center relative to the plate's pivot, in the scene's axes, from
// its true pose: for the printout and log only; the controller never sees
// it. Close enough to the plate's own axes at these tilts.
//
// ball_pose: the ball's world transform truth sensor.
// Returns: (x, y, z), in m.
// Example: Vec3 ball = TrueBallOnPlate(ball_pose);
Vec3 TrueBallOnPlate(const SensorHandle<truth::WorldTransform>& ball_pose) {
  auto ball = ball_pose.Read().value;
  // The ball's frame is at its bottom; its center is r along the frame's
  // own +y, wherever rolling has turned it.
  const Vector3 up = ball.Rotation().Rotate(Vector3(0.0F, 1.0F, 0.0F));
  const Vector3 center = ball.Translation() + (up * kBallRadius);
  // World (x, y, z) is the scene's (x, z, -y).
  return {
      center.X() - kPivot[0], center.Z() - kPivot[2], -(center.Y() - kPivot[1])
  };
}

// The plate: its pivot encoders and motors, the tracker watching its ball,
// and the two loops.
// Example: Plate plate(sim); plate.Control(time);
class Plate {
 public:
  // A plate over the rig's pivot encoders and motors and the plate camera.
  //
  // sim: the sim.
  // Example: Plate plate(sim);
  explicit Plate(const Simulation& sim)
      : gimbal_encoder_(sim.Sensor<Encoder>("gimbal_encoder")),
        plate_encoder_(sim.Sensor<Encoder>("plate_encoder")),
        tilt_x_(sim.Actuator<truth::Torque>("gimbal_motor")),
        tilt_z_(sim.Actuator<truth::Torque>("plate_motor")),
        tracker_(sim.Sensor<Camera>("plate_camera")) {}

  // What the tracker last reported: (x, z), in m.
  std::array<float, 2> Measured() const { return {measured_x_, measured_z_}; }

  // The two pivots' angles, as their encoders read them.
  //
  // Returns: (about X, about Z), in rad.
  // Example: auto [tilt_x, tilt_z] = plate.Tilts();
  std::array<float, 2> Tilts() const {
    return {
        gimbal_encoder_.Read().value.position,
        plate_encoder_.Read().value.position
    };
  }

  // One control tick: updates the outer loop on each sighting the tracker
  // hands over, slews the commanded tilt toward what the outer loop wants,
  // and drives the pivots to it. Until kHoldTime, holds kStartTilt.
  //
  // time: sim time, in s.
  // Example: plate.Control(time);
  void Control(float time) {
    BallTracker::Sample sample{};
    while (tracker_.Next(sample)) {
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
    Drive(tilt_x_, gimbal_encoder_, command_[0]);
    Drive(tilt_z_, plate_encoder_, command_[1]);
  }

 private:
  // Folds one sighting into the position and velocity estimate.
  //
  // sample: the sighting.
  // Example: Measure(sample);
  void Measure(const BallTracker::Sample& sample) {
    const float dt = sample.time - measured_time_;
    if (has_measurement_ && dt > 0.0F) {
      velocity_x_ +=
          kVelocitySmoothing * (((sample.x - measured_x_) / dt) - velocity_x_);
      velocity_z_ +=
          kVelocitySmoothing * (((sample.z - measured_z_) / dt) - velocity_z_);
    }
    measured_time_ = sample.time;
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

  // A pivot's motor: PD from its encoder's angle to `target`, clamped.
  //
  // motor: the pivot's motor.
  // encoder: its encoder.
  // target: the commanded angle, in rad.
  // Example: Drive(tilt_x_, gimbal_encoder_, command_[0]);
  static void Drive(
      const AngularActuator& motor,
      const SensorHandle<Encoder>& encoder,
      float target
  ) {
    const auto reading = encoder.Read().value;
    float torque = (kPivotGain * (target - reading.position)) -
                   (kPivotRateGain * reading.velocity);
    motor.Apply(std::clamp(torque, -kPivotTorqueLimit, kPivotTorqueLimit));
  }

  SensorHandle<Encoder> gimbal_encoder_;       // the X pivot's angle and rate
  SensorHandle<Encoder> plate_encoder_;        // the Z pivot's angle and rate
  AngularActuator tilt_x_;                     // the X pivot's motor
  AngularActuator tilt_z_;                     // the Z pivot's motor
  BallTracker tracker_;                        // the ball's only measurement
  std::array<float, 2> command_ = kStartTilt;  // rad, slewed
  bool has_measurement_ = false;               // whether a sighting has come in
  float measured_x_ = 0.0F;                    // m
  float measured_z_ = 0.0F;                    // m
  float measured_time_ = 0.0F;  // s, when the last image was taken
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
  // The ball's true pose, for the printout and log only.
  const auto ball_pose = sim.Sensor<truth::WorldTransform>("ball_pose");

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
      Vec3 ball = TrueBallOnPlate(ball_pose);
      auto measured = plate.Measured();
      BallTarget target = Target(sim_time);
      auto tilts = plate.Tilts();
      csv << sim_time << ',' << ball[0] << ',' << ball[2] << ',' << measured[0]
          << ',' << measured[1] << ',' << target.x << ',' << target.z << ','
          << tilts[0] << ',' << tilts[1] << '\n';
      next_sample += 0.01F;
    }
    if (args.headless && sim_time >= next_report) {
      Vec3 ball = TrueBallOnPlate(ball_pose);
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
        using achilles::display::EncoderChannel;
        renderer.Attach(
            ReadingView<Encoder>(
                sim.Sensor<Encoder>("gimbal_encoder"),
                {.channels = {EncoderChannel::kPosition}}
            ),
            "Gimbal tilt"
        );
        renderer.Attach(
            ReadingView<Encoder>(
                sim.Sensor<Encoder>("plate_encoder"),
                {.channels = {EncoderChannel::kPosition}}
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
