// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A box in some frame.

#pragma once

#include <cstddef>
#include <ostream>

#include "domain/geometry/rectangle.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/vector3.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::geometry {

// A box in some frame: its center, orientation R (whose columns are its own
// axes) and half-extents. Every query is branch-free -- a rotate, a per-axis
// clamp or sign, a select -- so a batch of boxes answers lane for lane. Zero
// half-extents make a segment or a point, which still answer. A working value
// an Op builds, not a field type.
// Example: Box<Batch> box(center, r, half_extents);
template <util::ArithmeticLike T>
class Box {
  using Vector3 = math::Vector3<T>;
  using Matrix3x3 = math::Matrix<T, 3, 3>;
  using Mask = decltype(std::declval<T>() == std::declval<T>());

 public:
  using ScalarType = T;

  // A box from its center, orientation and half-extents.
  //
  // center: its center.
  // rotation: R, whose columns are its axes.
  // half_extents: its half-extent along each axis, each >= 0.
  // Example: Box<float> box(c, Matrix3x3<float>::Identity(), h);
  constexpr Box(
      const Vector3& center,
      const Matrix3x3& rotation,
      const Vector3& half_extents
  )
      : center_(center),
        rotation_(rotation),
        inverse_(rotation.Transpose()),
        half_extents_(half_extents) {}

  // Picks a whole box per lane.
  //
  // mask: which lanes take if_true.
  // if_true: the box where the mask is set.
  // if_false: the box where it isn't.
  // Returns: the per-lane choice.
  // Example: auto reference = Box<Batch>::Select(a_wins, a, b);
  static constexpr Box Select(
      const Mask& mask, const Box& if_true, const Box& if_false
  ) {
    return Box(
        Vector3::Select(mask, if_true.center_, if_false.center_),
        Matrix3x3::Select(mask, if_true.rotation_, if_false.rotation_),
        Vector3::Select(mask, if_true.half_extents_, if_false.half_extents_)
    );
  }

  // Access
  constexpr const Vector3& Center() const { return center_; }
  constexpr const Matrix3x3& Rotation() const { return rotation_; }
  constexpr const Vector3& HalfExtents() const { return half_extents_; }
  // R_i, the box's i-th axis.
  //
  // i: 0, 1 or 2.
  // Returns: the unit axis.
  // Example: auto normal = box.Axis(2);
  constexpr Vector3 Axis(std::size_t i) const {
    return Vector3(rotation_.Column(i));
  }
  // h_i, the box's half-extent along R_i.
  constexpr T HalfExtent(std::size_t i) const { return half_extents_[i]; }

  // The box's closest point to `x`: c + R clamp(R^T (x - c), -h, h).
  //
  // x: the point.
  // Returns: the closest point on or in the box.
  // Example: auto nearest = box.Project(p);
  constexpr Vector3 Project(const Vector3& x) const {
    Vector3 local = inverse_ * (x - center_);
    return center_ + rotation_ * local.Clamp(-half_extents_, half_extents_);
  }
  // The box's furthest point along `dir`: c + sum_k R_k h_k sgn(R_k . dir).
  //
  // dir: the direction, any length.
  // Returns: the support point.
  // Example: auto deepest = box.Support(-normal);
  constexpr Vector3 Support(const Vector3& dir) const {
    Vector3 out = center_;
    for (std::size_t k = 0; k < 3; ++k) {
      Vector3 axis = Axis(k);
      out += axis * (HalfExtent(k) * util::Sign(axis.Dot(dir)));
    }
    return out;
  }
  // One of the box's eight corners: c + sum_k R_k h_k s_k, s_k = +-1 from bit k
  // of `corner`.
  //
  // corner: 0 .. 7.
  // Returns: the corner.
  // Example: for (std::size_t i = 0; i < 8; ++i) { box.Vertex(i); }
  constexpr Vector3 Vertex(std::size_t corner) const {
    Vector3 out = center_;
    for (std::size_t k = 0; k < 3; ++k) {
      T side(static_cast<float>(((corner >> k) & 1U) * 2U) - 1.0F);
      out += Axis(k) * (HalfExtent(k) * side);
    }
    return out;
  }
  // The box's half-width along an axis: h . |R^T L|, for a separating-axis
  // test.
  //
  // axis: L, a unit axis.
  // Returns: the half-width.
  // Example: T overlap = a.HalfWidth(l) + b.HalfWidth(l) - distance;
  constexpr T HalfWidth(const Vector3& axis) const {
    return half_extents_.Dot((inverse_ * axis).Abs());
  }
  // The face whose outward normal is most aligned with `dir`: axis k with the
  // largest |R_k . dir|, on dir's side, spanned by the other two -- picked per
  // lane by select.
  //
  // dir: the direction.
  // Returns: the face.
  // Example: Rectangle<Batch> face = box.FaceAlong(normal);
  constexpr Rectangle<T> FaceAlong(const Vector3& dir) const {
    T a0 = xsimd::abs(Axis(0).Dot(dir));
    T a1 = xsimd::abs(Axis(1).Dot(dir));
    T a2 = xsimd::abs(Axis(2).Dot(dir));
    Mask pick0 = (a0 >= a1) & (a0 >= a2);
    Mask pick1 = !pick0 & (a1 >= a2);

    Rectangle<T> face0 = Face(0, dir);
    Rectangle<T> face1 = Face(1, dir);
    Rectangle<T> face2 = Face(2, dir);
    return Rectangle<T>::Select(
        pick0, face0, Rectangle<T>::Select(pick1, face1, face2)
    );
  }

  // Printing
  friend std::ostream& operator<<(std::ostream& os, const Box& b) {
    os << "Box(" << b.center_ << ", " << b.half_extents_ << ")";
    return os;
  }

 private:
  // The face along +-R_k on dir's side, spanned by the other two axes.
  //
  // k: the face's axis.
  // dir: picks which of the two faces.
  // Returns: the face.
  // Example: return Face(2, dir);
  constexpr Rectangle<T> Face(std::size_t k, const Vector3& dir) const {
    std::size_t i = (k + 1) % 3;
    std::size_t j = (k + 2) % 3;
    Vector3 normal = Axis(k) * util::Sign(Axis(k).Dot(dir));
    return Rectangle<T>(
        center_ + normal * HalfExtent(k),
        normal,
        Axis(i),
        Axis(j),
        HalfExtent(i),
        HalfExtent(j)
    );
  }

  Vector3 center_;        // c
  Matrix3x3 rotation_;    // R, its axes as columns
  Matrix3x3 inverse_;     // R^T, kept since most queries need it
  Vector3 half_extents_;  // h, along each axis
};

}  // namespace achilles::domain::geometry
