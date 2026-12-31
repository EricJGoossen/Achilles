// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Tests for include/domain/geometry/barrel.hpp.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <xsimd/xsimd.hpp>

#include "domain/geometry/barrel.hpp"
#include "domain/geometry/box.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/vector3.hpp"

using achilles::domain::geometry::Barrel;
using achilles::domain::geometry::Box;
using Vector3 = achilles::domain::math::Vector3<float>;
using Matrix3x3 = achilles::domain::math::Matrix<float, 3, 3>;

namespace {

// An omni wheel's roller: 24 mm long, 18 mm across, on a 76 mm wheel.
constexpr float kHalfLength = 0.0108F;
constexpr float kRadius = 0.0091F;
constexpr float kCrown = 0.0759F;

Barrel<float> RollerAt(const Vector3& center, float tilt) {
  return {
      center,
      Vector3(std::cos(tilt), std::sin(tilt), 0.0F),
      kHalfLength,
      kRadius,
      kCrown
  };
}

float Gap(const Barrel<float>& barrel, const Box<float>& box, float t) {
  Vector3 center = barrel.CenterAt(t);
  return (box.Project(center) - center).Norm() - barrel.RadiusAt(t);
}

// The smallest gap any of the barrel's spheres leaves, by trying them all.
float SmallestGap(const Barrel<float>& barrel, const Box<float>& box) {
  constexpr int kSteps = 4000;
  float best = Gap(barrel, box, 0.0F);
  for (int i = -kSteps; i <= kSteps; ++i) {
    float t = kHalfLength * static_cast<float>(i) / kSteps;
    best = std::min(best, Gap(barrel, box, t));
  }
  return best;
}

}  // namespace

// The side is an arc of the crown's radius about a point beside the axis:
// every sphere touches it from inside.
TEST(Barrel, SpheresTouchTheCrownsArc) {
  Barrel<float> barrel = RollerAt(Vector3::Zero(), 0.0F);
  const Vector3 arc_center(0.0F, -(kCrown - kRadius), 0.0F);
  EXPECT_NEAR(barrel.RadiusAt(0.0F), kRadius, 1e-6F);
  for (float t : {-kHalfLength, -0.004F, 0.007F, kHalfLength}) {
    float reach = (barrel.CenterAt(t) - arc_center).Norm() + barrel.RadiusAt(t);
    EXPECT_NEAR(reach, kCrown, 1e-6F) << "t " << t;
  }
}

// A roller carried around its wheel touches the floor at the wheel's radius
// below the hub, wherever it is within its length: the wheel is round.
TEST(Barrel, KeepsAWheelRoundOnAFloor) {
  const Box<float> floor(
      Vector3(0.0F, -1.0F, 0.0F),
      Matrix3x3::Identity(),
      Vector3(1.0F, 1.0F, 1.0F)
  );
  constexpr float kHubHeight = 0.08F;
  constexpr float kArm = kCrown - kRadius;
  for (float angle : {-0.15F, -0.08F, 0.0F, 0.03F, 0.15F}) {
    Vector3 center(
        kArm * std::sin(angle), kHubHeight - (kArm * std::cos(angle)), 0.0F
    );
    Barrel<float> roller = RollerAt(center, angle);
    EXPECT_NEAR(
        Gap(roller, floor, roller.Nearest(floor)), kHubHeight - kCrown, 1e-6F
    ) << "angle "
      << angle;
  }
}

// Edges and corners have no closed form: the search has to match trying
// every sphere, with the nearest one inside the barrel and at its end.
TEST(Barrel, NearestMatchesTryingEverySphere) {
  const Box<float> box(
      Vector3(0.0F, -0.05F, 0.0F),
      Matrix3x3::Identity(),
      Vector3(0.05F, 0.05F, 0.05F)
  );
  for (float x : {0.0F, 0.045F, 0.05F, 0.055F, 0.07F}) {
    for (float z : {0.0F, 0.052F}) {
      for (float tilt : {-1.2F, -0.4F, 0.0F, 0.1F, 0.9F}) {
        Barrel<float> barrel = RollerAt(Vector3(x, 0.015F, z), tilt);
        EXPECT_NEAR(
            Gap(barrel, box, barrel.Nearest(box)),
            SmallestGap(barrel, box),
            2e-6F
        ) << "x "
          << x << " z " << z << " tilt " << tilt;
      }
    }
  }
}

// Sunk so deep that its axis is inside the box there is no direction to
// face; the middle sphere stands in, and nothing is NaN.
TEST(Barrel, InsideTheBoxUsesTheMiddle) {
  const Box<float> box(
      Vector3::Zero(), Matrix3x3::Identity(), Vector3(1.0F, 1.0F, 1.0F)
  );
  EXPECT_NEAR(RollerAt(Vector3::Zero(), 0.3F).Nearest(box), 0.0F, 1e-4F);
}

// Every lane answers for its own barrel, as the scalar does.
TEST(Barrel, LanesMatchScalars) {
  using Batch = xsimd::batch<float>;
  using BatchVector3 = achilles::domain::math::Vector3<Batch>;
  alignas(Batch::arch_type::alignment()) float x[Batch::size];
  for (std::size_t lane = 0; lane < Batch::size; ++lane) {
    x[lane] = 0.045F + (0.003F * static_cast<float>(lane));
  }
  const Barrel<Batch> barrels(
      BatchVector3(Batch::load_aligned(x), Batch(0.015F), Batch(0.0F)),
      BatchVector3(Batch(std::cos(0.4F)), Batch(std::sin(0.4F)), Batch(0.0F)),
      Batch(kHalfLength),
      Batch(kRadius),
      Batch(kCrown)
  );
  const Box<Batch> boxes(
      BatchVector3(Batch(0.0F), Batch(-0.05F), Batch(0.0F)),
      achilles::domain::math::Matrix<Batch, 3, 3>::Identity(),
      BatchVector3(Batch(0.05F), Batch(0.05F), Batch(0.05F))
  );
  const Box<float> box(
      Vector3(0.0F, -0.05F, 0.0F),
      Matrix3x3::Identity(),
      Vector3(0.05F, 0.05F, 0.05F)
  );
  Batch nearest = barrels.Nearest(boxes);
  for (std::size_t lane = 0; lane < Batch::size; ++lane) {
    Barrel<float> barrel = RollerAt(Vector3(x[lane], 0.015F, 0.0F), 0.4F);
    EXPECT_NEAR(nearest.get(lane), barrel.Nearest(box), 1e-6F) << lane;
  }
}
