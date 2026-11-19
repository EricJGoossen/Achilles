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

// One scan: a range per beam (meters), +infinity where a beam found nothing
// within the lidar's range. Beam i is channel i / horizontal_samples,
// azimuth step i % horizontal_samples.
struct LidarScan {
  std::array<float, kLidarMaxBeams> ranges{};
  std::uint32_t beams = 0;
};

// The nearest hit so far this sample, per beam: Observe narrows it body by
// body, Read turns it into the scan and starts it over.
struct LidarReturns {
  std::array<float, kLidarMaxBeams> nearest{};
};

// A body's world pose, its collision shape's pose within it, and the shape
// itself: what a lidar reads at its own body and scans at every body.
using LidarPose = quantity::WorldTransform;
using LidarShapePose = quantity::CollisionPose;
using LidarShapeExtents = quantity::CollisionExtents;
using LidarShapeRadius = quantity::CollisionRadius;

// A scanning lidar: casts a fan (or, with several channels, a stack of
// fans) of beams from its mount against every body's collision shape, and
// reports the range to the nearest hit per beam. Each sample, Observe runs
// once per body -- placing its shape in world, culling it with one compare
// when its bounding sphere is out of range, otherwise casting every beam
// against it -- and Read applies its error effects to each range. A beam
// starting inside a body (the lidar's own housing) doesn't see that body. Set
// a period (e.g. 0.1 s for 10 Hz): a lidar
// costs nothing on the ticks it isn't sampling.
class Lidar
    : public Sensor<Lidar, SimInputs<LidarPose>, LidarReturns, LidarScan> {
 public:
  using Scene = SceneInputs<
      LidarPose,
      LidarShapePose,
      LidarShapeExtents,
      LidarShapeRadius>;
  using Pose = LidarPose::Value;
  using Extents = LidarShapeExtents::Value;
  using Radius = LidarShapeRadius::Value;

  static constexpr std::string_view kListName = "lidar";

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
    float horizontal_fov = 2.0F * std::numbers::pi_v<float>;
    float vertical_fov = 0.0F;
    float min_range = 0.05F;
    float max_range = 30.0F;
    // Range errors, in meters, per beam (domain/error).
    domain::error::ConstantBias<float>::Params range_bias;
    domain::error::SampleNoise<float>::Params range_noise;
    domain::error::Quantize<float>::Params resolution;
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
  // Throws std::invalid_argument for no beams, more than kLidarMaxBeams, or
  // an empty range interval.
  Lidar(AttachmentOptions options, const Params& params)
      : Sensor(options), params_(params) {
    assert(!WhyInvalid(params_) && "Lidar: invalid params.");
    AimBeams();
  }

  std::uint32_t BeamCount() const {
    return params_.horizontal_samples * params_.channels;
  }

  // The scan's geometry and error settings, as configured -- for a
  // consumer that turns beams back into angles without repeating them in its
  // own config.
  const Params& GetParams() const { return params_; }

  void Initialize(const AttachmentTick& /*tick*/, LidarReturns* returns) const {
    returns->nearest.fill(params_.max_range);
  }

  void Observe(
      const AttachmentTick& /*tick*/,
      const Pose& pose,
      const Pose& body_pose,
      const Pose& shape_pose,
      const Extents& extents,
      const Radius& radius,
      LidarReturns* returns
  ) const {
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
  // Each beam's direction in the sensor's own axes -- fixed per instance,
  // so worked out once, with the rest of its configuration.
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

  Params params_;
  std::array<domain::math::Vector3<float>, kLidarMaxBeams> directions_{};
};

}  // namespace achilles::domain::sensing
