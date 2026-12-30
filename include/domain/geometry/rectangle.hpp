// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A flat rectangle in space.

#pragma once

#include <array>
#include <cstddef>
#include <ostream>
#include <xsimd/xsimd.hpp>

#include "domain/geometry/segment.hpp"
#include "domain/math/vector3.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::geometry {

// A flat rectangle in space: its center, unit normal, and two in-plane unit
// axes u, v with a half-extent along each -- a box's face, which face-contact
// clipping works on. A zero half-extent (a capsule's or sphere's degenerate
// face) still answers every query.
// Example: Rectangle<Batch> face = box.FaceAlong(normal);
template <util::ArithmeticLike T>
class Rectangle {
  using Vector3 = math::Vector3<T>;
  using Mask = decltype(std::declval<T>() == std::declval<T>());

 public:
  using ScalarType = T;

  // A segment's part inside a rectangle's prism, and which lanes have any part
  // inside at all.
  // Example: Clipped c = face.Clip(edge);
  struct Clipped {
    Segment<T> segment;  // the surviving part
    Mask valid;          // lanes with any part inside
  };

  // A rectangle from its parts.
  //
  // center: its center.
  // normal: its unit normal.
  // u: its first unit in-plane axis.
  // v: its second unit in-plane axis.
  // half_u: its half-extent along u.
  // half_v: its half-extent along v.
  // Example: Rectangle<float> face(c, n, u, v, hu, hv);
  constexpr Rectangle(
      const Vector3& center,
      const Vector3& normal,
      const Vector3& u,
      const Vector3& v,
      const T& half_u,
      const T& half_v
  )
      : center_(center),
        normal_(normal),
        u_(u),
        v_(v),
        half_u_(half_u),
        half_v_(half_v) {}

  // Picks a whole rectangle per lane.
  //
  // mask: which lanes take if_true.
  // if_true: the rectangle where the mask is set.
  // if_false: the rectangle where it isn't.
  // Returns: the per-lane choice.
  // Example: auto face = Rectangle<Batch>::Select(mask, a, b);
  static constexpr Rectangle Select(
      const Mask& mask, const Rectangle& if_true, const Rectangle& if_false
  ) {
    return Rectangle(
        Vector3::Select(mask, if_true.center_, if_false.center_),
        Vector3::Select(mask, if_true.normal_, if_false.normal_),
        Vector3::Select(mask, if_true.u_, if_false.u_),
        Vector3::Select(mask, if_true.v_, if_false.v_),
        util::Select(mask, if_true.half_u_, if_false.half_u_),
        util::Select(mask, if_true.half_v_, if_false.half_v_)
    );
  }

  // Access
  constexpr const Vector3& Center() const { return center_; }
  constexpr const Vector3& Normal() const { return normal_; }

  // Corner i of 4, counter-clockwise from (+u, +v): c + u h_u s_u + v h_v s_v.
  //
  // i: 0 .. 3.
  // Returns: the corner.
  // Example: auto p = face.Corner(0);
  constexpr Vector3 Corner(std::size_t i) const {
    constexpr std::array<float, 4> kSignU = {1.0F, -1.0F, -1.0F, 1.0F};
    constexpr std::array<float, 4> kSignV = {1.0F, 1.0F, -1.0F, -1.0F};
    return center_ + u_ * (half_u_ * T(kSignU[i])) +
           v_ * (half_v_ * T(kSignV[i]));
  }
  // Edge i, from corner i to corner i + 1.
  //
  // i: 0 .. 3.
  // Returns: the edge.
  // Example: Segment<Batch> edge = face.Edge(i);
  constexpr Segment<T> Edge(std::size_t i) const {
    return Segment<T>(Corner(i), Corner((i + 1) % 4));
  }

  // The signed height of `p` above the rectangle's plane: (p - c) . n.
  //
  // p: the point.
  // Returns: the height, positive on the normal's side.
  // Example: T depth = -face.Height(p);
  constexpr T Height(const Vector3& p) const {
    return (p - center_).Dot(normal_);
  }

  // Where the line through `p` along `dir` meets the rectangle's plane:
  // p + dir ((c - p) . n / (dir . n)).
  //
  // p: a point on the line.
  // dir: the line's direction.
  // Returns: the intersection.
  // Requires: dir does not lie in the plane.
  // Example: auto on_face = face.Hit(p, normal);
  constexpr Vector3 Hit(const Vector3& p, const Vector3& dir) const {
    return p + dir * ((center_ - p).Dot(normal_) / dir.Dot(normal_));
  }

  // The part of `segment` inside the rectangle's prism -- between its four side
  // planes, at any height -- by Liang-Barsky: each side pair bounds the segment
  // parameter, and it survives where all of them and [0, 1] overlap.
  //
  // segment: the segment to clip.
  // Returns: the surviving part, and which lanes have one.
  // Example: Clipped inside = reference.Clip(incident.Edge(i));
  constexpr Clipped Clip(const Segment<T>& segment) const {
    T lo(0);
    T hi(1);
    Interval(segment, u_, half_u_, lo, hi);
    Interval(segment, v_, half_v_, lo, hi);
    return Clipped{Segment<T>(segment.At(lo), segment.At(hi)), lo <= hi};
  }

  // Printing
  friend std::ostream& operator<<(std::ostream& os, const Rectangle& r) {
    os << "Rectangle(" << r.center_ << ", " << r.normal_ << ")";
    return os;
  }

 private:
  // Narrows [lo, hi] to where `segment` satisfies -h <= (p(t) - c) . axis <= h.
  // A degenerate side pair (h = 0) gets a little slack, since it's only hit to
  // rounding.
  //
  // segment: the segment.
  // axis: the side pair's axis.
  // half: its half-extent.
  // lo: (out) the interval's start, narrowed.
  // hi: (out) the interval's end, narrowed.
  // Example: Interval(segment, u_, half_u_, lo, hi);
  constexpr void Interval(
      const Segment<T>& segment,
      const Vector3& axis,
      const T& half,
      T& lo,
      T& hi
  ) const {
    // A degenerate side pair (h = 0) is only hit to rounding, so it gets
    // a little slack.
    constexpr float kSlack = 1e-6F;
    constexpr float kParallel = 1e-12F;
    T start = (segment.Start() - center_).Dot(axis);
    T rate = segment.Direction().Dot(axis);
    T safe_rate =
        util::Select(xsimd::abs(rate) > T(kParallel), rate, T(kParallel));
    T bound = half + T(kSlack);
    T t0 = (-bound - start) / safe_rate;
    T t1 = (bound - start) / safe_rate;
    lo = xsimd::max(lo, xsimd::min(t0, t1));
    hi = xsimd::min(hi, xsimd::max(t0, t1));
  }

  Vector3 center_;  // c
  Vector3 normal_;  // n, a unit vector
  Vector3 u_;       // the first in-plane unit axis
  Vector3 v_;       // the second in-plane unit axis
  T half_u_;        // h_u, along u
  T half_v_;        // h_v, along v
};

}  // namespace achilles::domain::geometry
