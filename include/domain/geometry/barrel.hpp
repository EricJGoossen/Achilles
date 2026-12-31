// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A barrel: a capsule whose side bulges along an arc, like an omni wheel's
// roller.

#pragma once

#include <cstddef>
#include <ostream>
#include <utility>
#include <xsimd/xsimd.hpp>

#include "domain/geometry/box.hpp"
#include "domain/math/vector3.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::geometry {

// A capsule whose side is an arc of radius R (its crown) instead of a
// straight line: the spheres centered on its axis that touch that arc from
// inside. Whatever touches a barrel touches one of those spheres, so
// collision swaps the barrel for that sphere. With R an omni wheel's outer
// radius, the rollers make the wheel round. A working value, never stored.
// Example: Barrel<float> roller(c, axis, 0.011F, 0.009F, 0.076F);
template <util::ArithmeticLike T>
class Barrel {
  using Vector3 = math::Vector3<T>;
  using Mask = decltype(std::declval<T>() == std::declval<T>());

 public:
  using ScalarType = T;

  // A barrel in some frame.
  //
  // center: its middle, m.
  // axis: the unit vector it is round about.
  // half_length: how far the sphere centers reach from the middle, m.
  // radius: its radius at the middle, m.
  // crown: R, the arc's radius, m; at least `radius`.
  // Example: Barrel<float> roller(c, axis, 0.011F, 0.009F, 0.076F);
  constexpr Barrel(
      const Vector3& center,
      const Vector3& axis,
      const T& half_length,
      const T& radius,
      const T& crown
  )
      : center_(center),
        axis_(axis),
        half_length_(half_length),
        crown_(crown),
        arc_offset_(xsimd::max(crown - radius, T(kMinLength))) {}

  // The center of the sphere at t along the axis, c + t a.
  //
  // t: distance from the middle, m.
  // Returns: the point, m.
  // Example: Vector3<float> middle = roller.CenterAt(0.0F);
  constexpr Vector3 CenterAt(const T& t) const { return center_ + axis_ * t; }

  // The radius of the sphere at t, R - sqrt((R - r)^2 + t^2).
  //
  // t: distance from the middle, m.
  // Returns: the radius, m.
  // Example: float r = roller.RadiusAt(0.0F);
  constexpr T RadiusAt(const T& t) const { return crown_ - ArcDistance(t); }

  // Where along the axis the sphere nearest a box's surface sits. Exact
  // against a face; within half_length / 2^kBisections against an edge or a
  // corner. A sphere centered inside the box counts as facing it squarely.
  //
  // box: the other shape's inner box.
  // Returns: t, within the half-length, m.
  // Example: T t = roller.Nearest(floor);
  constexpr T Nearest(const Box<T>& box) const {
    // gap(t) = |box - c(t)| - r(t) is convex, so its slope's sign says which
    // side of t the minimum is on.
    T low = -half_length_;
    T high = half_length_;
    for (std::size_t i = 0; i < kBisections; ++i) {
      T t = (low + high) * T(0.5F);
      Mask past = t > ArcDistance(t) * Lean(box, t);
      high = util::Select(past, t, high);
      low = util::Select(past, low, t);
    }
    // The slope is zero at t = (R - r) s / sqrt(1 - s^2), and a face's s
    // is the same from every t.
    T s = Lean(box, (low + high) * T(0.5F));
    T flat = arc_offset_ * s /
             xsimd::sqrt(xsimd::max(T(1.0F) - s * s, T(kMinCosineSq)));
    return xsimd::min(xsimd::max(flat, low), high);
  }

  // Prints the barrel.
  friend std::ostream& operator<<(std::ostream& os, const Barrel& b) {
    os << "Barrel(" << b.center_ << ", " << b.axis_ << ")";
    return os;
  }

 private:
  // Halvings of the axis in Nearest: 256ths of its length.
  static constexpr std::size_t kBisections = 8;
  static constexpr float kMinLength = 1e-6F;     // m, keeps divisions finite
  static constexpr float kMinCosineSq = 1e-12F;  // the same, for 1 - s^2

  // sqrt((R - r)^2 + t^2): from the arc's center to the axis at t.
  constexpr T ArcDistance(const T& t) const {
    return xsimd::sqrt(arc_offset_ * arc_offset_ + t * t);
  }

  // s = a . n, with n the direction from the axis at t to the box; 0 inside.
  constexpr T Lean(const Box<T>& box, const T& t) const {
    Vector3 center = CenterAt(t);
    Vector3 to_box = box.Project(center) - center;
    T length = xsimd::sqrt(to_box.SquaredNorm());
    return util::Select(
        length > T(kMinLength),
        axis_.Dot(to_box) / xsimd::max(length, T(kMinLength)),
        T(0.0F)
    );
  }

  Vector3 center_;
  Vector3 axis_;
  T half_length_;
  T crown_;
  T arc_offset_;  // R - r: from the arc's center to the axis at the middle
};

}  // namespace achilles::domain::geometry
