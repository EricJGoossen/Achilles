// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A scanning lidar.

#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

#include "domain/error/error_model.hpp"
#include "domain/error/loss_model.hpp"
#include "domain/geometry/ray.hpp"
#include "domain/geometry/swept_box.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"
#include "domain/random/counter_rng.hpp"
#include "domain/sensing/sensor.hpp"
#include "domain/setting/setting.hpp"
#include "domain/spatial/transform.hpp"

namespace achilles::domain::sensing {

// How many beams one lidar can cast: the fixed capacity that keeps its
// records a fixed size. How many it actually casts is a setting, up to this.
inline constexpr std::size_t kLidarMaxBeams = 1024;

// One scan: a range per beam, +infinity where a beam found nothing within
// range. Beam i is channel i / horizontal_samples, azimuth step
// i % horizontal_samples.
// Example: float ahead = sim.Sensor<Lidar>("lidar").Read().value.ranges[0];
struct LidarScan {
  std::array<float, kLidarMaxBeams> ranges{};  // m per beam; +inf for none
  std::uint32_t beams = 0;                     // how many are cast
};

// The nearest hit so far this sample, per beam: Observe narrows it body by
// body, Read turns it into the scan and starts it over.
// Example: returns.nearest.fill(max_range);
struct LidarReturns {
  std::array<float, kLidarMaxBeams> nearest{};  // m per beam
};

// A body's world pose: what a lidar reads at its own body and at every body.
using LidarPose = quantity::WorldTransform;
// A body's collision shape's pose within it.
using LidarShapePose = quantity::CollisionPose;
// A body's collision shape's inner half-extents.
using LidarShapeExtents = quantity::CollisionExtents;
// A body's collision shape's radius.
using LidarShapeRadius = quantity::CollisionRadius;
// A body's collision groups.
using LidarShapeGroup = quantity::CollisionGroup;

// A scanning lidar: casts a fan (or, with several channels, a stack of fans)
// of beams from its mount against every body's collision shape, and reports
// the range to the nearest hit per beam. Each sample, Observe runs once per
// body, culling it when out of range; Read applies the error effects. A beam
// starting inside a body (its own housing) doesn't see it, nor a body in
// ignore_groups: say the robot it rides, which a real one sees past through
// gaps the collision shapes don't have. Set a period: it costs nothing on
// ticks it isn't sampling.
// Example: sim.Sensor<Lidar>("front_lidar").Read().value.ranges;
class Lidar
    : public Sensor<Lidar, SimInputs<LidarPose>, LidarReturns, LidarScan> {
 public:
  using Scene = SceneInputs<
      LidarPose,
      LidarShapePose,
      LidarShapeExtents,
      LidarShapeRadius,
      LidarShapeGroup>;
  using Pose = LidarPose::Value;
  using Extents = LidarShapeExtents::Value;
  using Radius = LidarShapeRadius::Value;
  using Group = LidarShapeGroup::Value;

  static constexpr std::string_view kListName = "lidar";  // its .arow kind

  // Its settings.
  // Example: Lidar::Params{.horizontal_samples = 360, .max_range = 10.0F}
  struct Params {
    // Where the lidar sits on its body: a pose in the body's frame. Sensor
    // axes: x forward, y left, z up.
    domain::spatial::Transform<float> body_from_sensor;
    // Beams per channel, spread evenly across horizontal_fov (radians,
    // centered on +x).
    std::uint32_t horizontal_samples = 360;
    // Channels, spread evenly across vertical_fov (radians, centered on the
    // horizontal plane); one channel is a planar scanner.
    std::uint32_t channels = 1;
    float horizontal_fov = 2.0F * std::numbers::pi_v<float>;  // rad
    float vertical_fov = 0.0F;                                // rad
    float min_range = 0.05F;  // m: nearer hits aren't seen
    float max_range = 30.0F;  // m: farther hits aren't seen
    // Collision groups it doesn't see, a bit each as in collision_group.
    std::uint32_t ignore_groups = 0;
    // Range errors, in meters, per beam (domain/error).
    domain::error::ConstantBias<float>::Params range_bias;  // offset
    domain::error::SampleNoise<float>::Params range_noise;  // per sample
    domain::error::Quantize<float>::Params resolution;      // range step
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::MountSetting{&Params::body_from_sensor, false},
      setting::Setting{"horizontal_samples", &Params::horizontal_samples},
      setting::Setting{"channels", &Params::channels},
      setting::Setting{"horizontal_fov", &Params::horizontal_fov},
      setting::Setting{"vertical_fov", &Params::vertical_fov},
      setting::Setting{"min_range", &Params::min_range},
      setting::Setting{"max_range", &Params::max_range},
      setting::Setting{"ignore_groups", &Params::ignore_groups},
      setting::Setting{
          "range_bias",
          &Params::range_bias,
          &domain::error::ConstantBias<float>::Params::bias
      },
      setting::Setting{
          "range_noise",
          &Params::range_noise,
          &domain::error::SampleNoise<float>::Params::sigma
      },
      setting::Setting{
          "resolution",
          &Params::resolution,
          &domain::error::Quantize<float>::Params::resolution
      },
  };

  // What's wrong with `params` -- no beams or more than the lidar holds, or
  // ranges out of order -- or nothing.
  //
  // params: its settings.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = Lidar::WhyInvalid(params)) { throw ...; }
  static std::optional<std::string> WhyInvalid(const Params& params) {
    const std::uint64_t beams =
        std::uint64_t{params.horizontal_samples} * params.channels;
    if (beams == 0 || beams > kLidarMaxBeams) {
      return "Lidar: horizontal_samples * channels must be in [1, "
             "kLidarMaxBeams].";
    }
    if (params.min_range < 0.0F || params.max_range <= params.min_range) {
      return "Lidar: needs 0 <= min_range < max_range.";
    }
    return std::nullopt;
  }

  Lidar() = default;
  // A lidar from its settings, its beams aimed once.
  //
  // options: its period.
  // params: its mount, geometry and range errors.
  // Requires: WhyInvalid(params) is empty.
  // Example: Lidar lidar(AttachmentOptions{.period = 0.1F}, params);
  Lidar(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {
    assert(!WhyInvalid(params_) && "Lidar: invalid params.");
    AimBeams();
  }

  // How many beams it casts: horizontal_samples * channels.
  std::uint32_t BeamCount() const {
    return params_.horizontal_samples * params_.channels;
  }

  // Its geometry and error settings, as configured: for a consumer turning
  // beams back into angles without repeating them.
  const Params& GetParams() const { return params_; }

  // Starts every beam at max_range, nothing hit yet.
  //
  // returns: (out) its per-beam nearest hits.
  // Example: lidar.Initialize(tick, &returns);
  void Initialize(const AttachmentTick& /*tick*/, LidarReturns* returns) const {
    returns->nearest.fill(params_.max_range);
  }

  // One body of a sample: narrows every beam's nearest hit against the body's
  // collision shape, unless it's in an ignored group or its bounding sphere is
  // out of range.
  //
  // pose: the lidar's own body's pose in world.
  // body_pose: the scanned body's pose in world.
  // shape_pose: its collision shape's pose within it.
  // extents: the shape's inner half-extents.
  // radius: the shape's radius.
  // group: the collision groups it's in.
  // returns: (out) the nearest hit per beam so far.
  // Example: lidar.Observe(tick, pose, body, shape, half, radius, group, &out);
  void Observe(
      const AttachmentTick& /*tick*/,
      const Pose& pose,
      const Pose& body_pose,
      const Pose& shape_pose,
      const Extents& extents,
      const Radius& radius,
      const Group& group,
      LidarReturns* returns
  ) const {
    if ((group & Group(static_cast<std::int32_t>(params_.ignore_groups))) !=
        Group::Zero()) {
      return;
    }
    const domain::geometry::SweptBox<float> shape(extents, radius.Value());
    const float bound = extents.Norm() + radius.Value();
    if (bound <= 0.0F) {
      return;
    }
    // The lidar's frame in the shape's: an unset (zero) shape rotation
    // reads as identity, as the broad phase reads it.
    const domain::math::Quaternion<float>& q = shape_pose.Rotation();
    const domain::spatial::Transform<float> body_from_shape(
        shape_pose.Translation(),
        q.SquaredNorm() == 0.0F ? domain::math::Quaternion<float>() : q
    );
    const domain::spatial::Transform<float> shape_from_sensor =
        (body_pose * body_from_shape).Inverse() *
        (pose * params_.body_from_sensor);
    const domain::math::Vector3<float> origin = shape_from_sensor.Translation();
    if (origin.Norm() - bound > params_.max_range) {
      return;
    }

    const std::uint32_t count = BeamCount();
    for (std::uint32_t i = 0; i < count; ++i) {
      const domain::geometry::RayHit<float> hit = shape.Cast(
          domain::geometry::Ray<float>(
              origin, shape_from_sensor.Rotation().Rotate(directions_[i])
          ),
          params_.min_range,
          returns->nearest[i]
      );
      if (hit.hit) {
        returns->nearest[i] = hit.distance;
      }
    }
  }

  // One sample: each beam's nearest hit through the range errors, then the
  // returns start over.
  //
  // tick: this tick, keying its noise.
  // pose: its own body's pose, unused: Observe placed every beam.
  // returns: (out) the nearest hits, reset to max_range.
  // out: (out) the scan, in m.
  // Example: lidar.Read(tick, pose, &returns, &scan);
  void Read(
      const AttachmentTick& tick,
      const Pose& /*pose*/,
      LidarReturns* returns,
      LidarScan* out
  ) const {
    using Bias = domain::error::ConstantBias<float>;
    using Noise = domain::error::SampleNoise<float>;
    using Resolution = domain::error::Quantize<float>;
    domain::random::CounterRng rng(tick.stream, tick.tick);
    Bias::State bias;
    Noise::State noise;
    Resolution::State resolution;
    const std::uint32_t count = BeamCount();
    out->beams = count;
    for (std::uint32_t i = 0; i < count; ++i) {
      float range = returns->nearest[i];
      returns->nearest[i] = params_.max_range;
      if (range >= params_.max_range) {
        out->ranges[i] = std::numeric_limits<float>::infinity();
        continue;
      }
      range = Bias::Apply(params_.range_bias, bias, rng, tick.dt, range);
      range = Noise::Apply(params_.range_noise, noise, rng, tick.dt, range);
      range = Resolution::Apply(
          params_.resolution, resolution, rng, tick.dt, range
      );
      out->ranges[i] = std::clamp(range, params_.min_range, params_.max_range);
    }
  }

 private:
  // Works out each beam's direction in the sensor's own axes: fixed per
  // instance, so once, with the rest of its configuration.
  //
  // Example: AimBeams();
  void AimBeams() {
    const std::uint32_t count = BeamCount();
    const float azimuth_step =
        params_.horizontal_fov / static_cast<float>(params_.horizontal_samples);
    const float elevation_step =
        params_.channels > 1
            ? params_.vertical_fov / static_cast<float>(params_.channels - 1)
            : 0.0F;
    for (std::uint32_t i = 0; i < count; ++i) {
      const std::uint32_t channel = i / params_.horizontal_samples;
      const std::uint32_t step = i % params_.horizontal_samples;
      const float azimuth = (-0.5F * params_.horizontal_fov) +
                            ((static_cast<float>(step) + 0.5F) * azimuth_step);
      const float elevation =
          params_.channels > 1
              ? (-0.5F * params_.vertical_fov) +
                    (static_cast<float>(channel) * elevation_step)
              : 0.0F;
      directions_[i] = domain::math::Vector3<float>(
          std::cos(elevation) * std::cos(azimuth),
          std::cos(elevation) * std::sin(azimuth),
          std::sin(elevation)
      );
    }
  }

  Params params_;  // its settings
  // Each beam's unit direction, in sensor axes (AimBeams).
  std::array<domain::math::Vector3<float>, kLidarMaxBeams> directions_{};
};

}  // namespace achilles::domain::sensing
