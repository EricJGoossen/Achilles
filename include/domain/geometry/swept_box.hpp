// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The sphere-swept box every body collides as.

#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>

#include "domain/geometry/ray.hpp"
#include "domain/math/vector3.hpp"

namespace achilles::domain::geometry {

// The points within `radius` of a box with half-extents `extents`, in the
// shape's own frame: the collision shape every body carries
// (algorithms/broad_phase/broad_phase_data.hpp). Scalar only, like Ray: its
// cast branches on each ray's own data.
// Example: SweptBox<float> shape(Vector3<float>(0.1F, 0.1F, 0.1F), 0.01F);
template <std::floating_point T>
class SweptBox {
  using Vector3 = math::Vector3<T>;

 public:
  using ScalarType = T;

  // A swept box from its inner box and radius.
  //
  // extents: the inner box's half-extents, in m.
  // radius: how far it's swept out, in m.
  // Example: SweptBox<float> sphere(Vector3<float>::Zero(), 0.5F);
  constexpr SweptBox(const Vector3& extents, T radius)
      : extents_(extents), radius_(radius) {}

  // Access
  constexpr const Vector3& Extents() const { return extents_; }
  constexpr T Radius() const { return radius_; }

  // The signed distance from `p` to the surface.
  //
  // p: the point, in shape coordinates.
  // Returns: the distance, in m, negative inside.
  // Example: float d = shape.Distance(p);
  T Distance(const Vector3& p) const {
    const Vector3 q = p.Abs() - extents_;
    const Vector3 outside = q.Max(Vector3::Zero());
    const T inside = std::min(std::max({q.X(), q.Y(), q.Z()}), T{0});
    return outside.Norm() + inside - radius_;
  }

  // Casts a ray at the shape. A bounding sphere culls almost every miss with
  // one quadratic; the rest is sphere-traced on Distance, which needs no case
  // split over faces, edges and corners. A ray starting inside doesn't see it.
  //
  // ray: the ray, in shape coordinates.
  // min_range: the nearest distance searched, in m.
  // max_range: the furthest distance searched, in m.
  // tolerance: how close the trace counts as a hit, in m.
  // Returns: the first hit, or max_range and no hit.
  // Example: RayHit<float> hit = shape.Cast(beam, 0.05F, 10.0F);
  RayHit<T> Cast(
      const Ray<T>& ray, T min_range, T max_range, T tolerance = T{1e-4}
  ) const {
    constexpr int kMaxSteps = 64;
    const RayHit<T> miss{max_range, false};

    // Bounding sphere: |origin + t d|^2 = R^2.
    const T bound = extents_.Norm() + radius_;
    if (bound <= T{0}) {
      return miss;
    }
    const T b = ray.Origin().Dot(ray.Direction());
    const T c = ray.Origin().SquaredNorm() - (bound * bound);
    const T discriminant = (b * b) - c;
    if (discriminant < T{0}) {
      return miss;
    }
    const T root = std::sqrt(discriminant);
    const T enter = std::max(-b - root, min_range);
    const T leave = std::min(-b + root, max_range);
    if (enter > leave) {
      return miss;
    }
    if (Distance(ray.At(min_range)) < T{0}) {
      return miss;
    }

    T t = enter;
    for (int step = 0; step < kMaxSteps && t <= leave; ++step) {
      const T d = Distance(ray.At(t));
      if (d < tolerance) {
        return RayHit<T>{t, true};
      }
      t += d;
    }
    return miss;
  }

 private:
  Vector3 extents_;  // the inner box's half-extents, m
  T radius_;         // how far it's swept out, m
};

}  // namespace achilles::domain::geometry
