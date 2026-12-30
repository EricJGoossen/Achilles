// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A ray and its hit, for range sensors.

#pragma once

#include <concepts>

#include "domain/math/vector3.hpp"

namespace achilles::domain::geometry {

// The half-line origin + t direction, t >= 0: what a range sensor's beam is
// cast along. Scalar only (T floating-point, never a batch): every query on a
// ray branches on that ray's own data.
// Example: Ray<float> beam(sensor_origin, direction);
template <std::floating_point T>
class Ray {
  using Vector3 = math::Vector3<T>;

 public:
  using ScalarType = T;

  // A ray from its origin along its direction.
  //
  // origin: where it starts.
  // direction: which way it points, a unit vector.
  // Example: Ray<float> beam(Vector3<float>::Zero(), Vector3<float>::UnitX());
  constexpr Ray(const Vector3& origin, const Vector3& direction)
      : origin_(origin), direction_(direction) {}

  // Access
  constexpr const Vector3& Origin() const { return origin_; }
  constexpr const Vector3& Direction() const { return direction_; }
  // The point at distance `t` along the ray.
  //
  // t: the distance, in m.
  // Returns: origin + t direction.
  // Example: auto hit_point = beam.At(hit.distance);
  constexpr Vector3 At(T t) const { return origin_ + (direction_ * t); }

 private:
  Vector3 origin_;     // where it starts
  Vector3 direction_;  // a unit vector
};

// What a ray cast reports: the distance along the ray to the first hit, or the
// far end of the range searched when nothing is hit within it.
// Example: RayHit<float> hit = box.Cast(beam, max_range);
template <std::floating_point T>
struct RayHit {
  T distance;  // m along the ray
  bool hit;    // whether anything was hit within the range
};

}  // namespace achilles::domain::geometry
