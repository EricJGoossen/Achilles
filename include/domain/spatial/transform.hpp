// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Rigid transforms, with `Exp` and `Log`.

#pragma once

#include <cstddef>

#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"
#include "dual.hpp"
#include "inertia.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::spatial {

// A rigid transform over T, a scalar or a batch: a rotation, then a
// translation, carrying points, spatial vectors and inertias from one frame
// into another. Identity by default.
// Example: Transform<float> world_from_body(position, orientation);
template <util::ArithmeticLike T>
class Transform {
  using Mask = decltype(std::declval<T>() == std::declval<T>());

  using Vector3 = math::Vector3<T>;
  using Quaternion = math::Quaternion<T>;

 public:
  using ScalarType = T;

  constexpr Transform() : translation_(), rotation_() {}
  // A transform from its parts.
  //
  // translation: where the source frame's origin lands, in m.
  // rotation: the source frame's orientation, a unit quaternion.
  // Example: Transform<float> x(Vector3<float>(0, 0, 1), q);
  constexpr Transform(const Vector3& translation, const Quaternion& rotation)
      : translation_(translation), rotation_(rotation) {}
  // A transform from its seven numbers, as an .arow gives them.
  //
  // tx: translation x, in m.
  // ty: translation y, in m.
  // tz: translation z, in m.
  // qw: rotation w.
  // qx: rotation x.
  // qy: rotation y.
  // qz: rotation z.
  // Example: Transform<float> x(0, 0, 1, 1, 0, 0, 0);
  constexpr Transform(T tx, T ty, T tz, T qw, T qx, T qy, T qz)
      : translation_(tx, ty, tz), rotation_(qw, qx, qy, qz) {}

  static constexpr Transform<T> Identity() {
    return {Vector3::Zero(), Quaternion::Identity()};
  }
  constexpr Transform<T>& SetIdentity() {
    *this = Identity();
    return *this;
  }
  // The transform a twist sweeps in unit time: its angular half through
  // Quaternion::Exp, its linear half as is.
  //
  // v: the twist, (rotation vector, translation).
  // Returns: the transform.
  // Example: x_joint *= Transform<float>::Exp(s_qd * dt);
  static constexpr Transform<T> Exp(const SpatialVelocity<T>& v) {
    return {v.Linear(), Quaternion::Exp(v.Angular())};
  }
  static constexpr Transform<T> PaddingSeed() { return Identity(); }

  // Exp's inverse: the rotation vector and the translation, so Exp(Log(x)) ==
  // x, and a joint's coordinate along a subspace column s is s . Log(x).
  //
  // Returns: (rotation vector, translation).
  // Example: float theta = s.Column(0).Dot(x.Log().AsMatrix());
  constexpr SpatialPosition<T> Log() const {
    return {rotation_.Log(), translation_};
  }

  // Access
  constexpr const Vector3& Translation() const { return translation_; }
  constexpr const Quaternion& Rotation() const { return rotation_; }

  // Renormalizes the rotation in place: repeated composition, tick after tick,
  // lets rounding drift its norm from 1. A near-zero rotation, which a
  // zero-filled padding row holds, becomes the identity first, per lane, so it
  // never divides by zero.
  //
  // Returns: this transform.
  // Example: x_joint.NormalizeRotationInPlace();
  constexpr Transform<T>& NormalizeRotationInPlace() {
    auto near_zero = rotation_.SquaredNorm() < T{1e-12};
    rotation_ = Quaternion(
        util::Select(near_zero, T{1}, rotation_.W()),
        util::Select(near_zero, T{0}, rotation_.X()),
        util::Select(near_zero, T{0}, rotation_.Y()),
        util::Select(near_zero, T{0}, rotation_.Z())
    );
    rotation_.NormalizeInPlace();
    return *this;
  }

  constexpr std::tuple<Vector3, Quaternion> ToTuple() const {
    return std::make_tuple(translation_, rotation_);
  }

  friend constexpr Mask operator==(const Transform& a, const Transform& b) {
    return a.translation_ == b.translation_ && a.rotation_ == b.rotation_;
  }
  friend constexpr Mask operator!=(const Transform& a, const Transform& b) {
    return a.translation_ != b.translation_ || a.rotation_ != b.rotation_;
  }
  // Whether translation and rotation are both within `epsilon` of `other`'s.
  //
  // other: the transform to compare with.
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where both are.
  // Example: EXPECT_TRUE(util::AllTrue(x.IsApprox(expected)));
  constexpr Mask IsApprox(const Transform& other, float epsilon = 1e-5) const {
    return translation_.IsApprox(other.translation_, epsilon) &&
           rotation_.IsApprox(other.rotation_, epsilon);
  }
  // Whether this is within `epsilon` of the identity.
  //
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where it is.
  // Example: if (util::AllTrue(x.IsZero())) { ... }
  constexpr Mask IsZero(float epsilon = 1e-8) const {
    return translation_.IsZero(epsilon) &&
           rotation_.IsApprox(Quaternion::Identity(), epsilon);
  }

  // Composition: `other`, then this.
  //
  // other: the transform applied first.
  // Returns: this * other.
  // Example: auto world_from_child = world_from_parent * parent_from_child;
  constexpr Transform<T> operator*(const Transform<T>& other) const {
    return Transform<T>(
        rotation_.Rotate(other.translation_) + translation_,
        rotation_ * other.rotation_
    );
  }
  // Composes `other` onto the right of this, in place.
  //
  // other: the transform applied first.
  // Returns: this transform.
  // Example: x_joint *= Transform<float>::Exp(s_qd * dt);
  constexpr Transform<T>& operator*=(const Transform<T>& other) {
    translation_ = rotation_.Rotate(other.translation_) + translation_;
    rotation_ *= other.rotation_;
    return *this;
  }

  // The inverse transform.
  //
  // Returns: x^-1.
  // Example: auto body_from_world = world_from_body.Inverse();
  constexpr Transform<T> Inverse() const {
    Quaternion inv_rot = rotation_.Conjugate();
    return Transform<T>(inv_rot.Rotate(-translation_), inv_rot);
  }
  // Inverts this in place.
  //
  // Returns: this transform.
  // Example: x.InverseInPlace();
  constexpr Transform<T>& InverseInPlace() {
    *this = Inverse();
    return *this;
  }

  // A 6x6 spatial operator carried into this transform's destination frame:
  // X m X^T, X = [R, t^ R; 0, R]. Worked block by block, with
  // m = [A, B; C, D]:
  //
  //   X m X^T = [P R^T + (Q R^T) t^T,  Q R^T;
  //              (R C) R^T + (R D R^T) t^T,  R D R^T],
  //   P = R A + t^ (R C),  Q = R B + t^ (R D),
  //
  // eight 3x3 products and four cross-product passes, not two 6x6 products.
  //
  // m: the operator, in the source frame.
  // Returns: it in the destination frame.
  // Example: auto i_world = world_from_body.Apply(i_body);
  constexpr math::Matrix6x6<T> Apply(const math::Matrix6x6<T>& m) const {
    const math::Matrix3x3<T> r = rotation_.ToRotationMatrix();
    const math::Matrix3x3<T> r_t = r.Transpose();
    const math::Matrix3x3<T> rc = r * Block(m, 3, 0);
    const math::Matrix3x3<T> rd = r * Block(m, 3, 3);
    const math::Matrix3x3<T> p = r * Block(m, 0, 0) + CrossColumns(rc);
    const math::Matrix3x3<T> q = r * Block(m, 0, 3) + CrossColumns(rd);
    const math::Matrix3x3<T> top_right = q * r_t;
    const math::Matrix3x3<T> bottom_right = rd * r_t;
    math::Matrix6x6<T> result;
    result.SetSubmatrix(0, 0, p * r_t + CrossRows(top_right));
    result.SetSubmatrix(0, 3, top_right);
    result.SetSubmatrix(3, 0, rc * r_t + CrossRows(bottom_right));
    result.SetSubmatrix(3, 3, bottom_right);
    return result;
  }
  // A velocity carried into the destination frame.
  //
  // v: the velocity, in the source frame.
  // Returns: it in the destination frame.
  // Example: auto v_world = world_from_body.Apply(v_body);
  constexpr SpatialVelocity<T> Apply(const SpatialVelocity<T>& v) const {
    Vector3 omega_dst = rotation_.Rotate(v.Angular());
    Vector3 v_dst =
        rotation_.Rotate(v.Linear()) + translation_.Cross(omega_dst);
    return {omega_dst, v_dst};
  }
  // An acceleration carried into the destination frame.
  //
  // a: the acceleration, in the source frame.
  // Returns: it in the destination frame.
  // Example: auto a_world = world_from_body.Apply(a_body);
  constexpr SpatialAcceleration<T> Apply(const SpatialAcceleration<T>& a
  ) const {
    Vector3 omega_dst = rotation_.Rotate(a.Angular());
    Vector3 v_dst =
        rotation_.Rotate(a.Linear()) + translation_.Cross(omega_dst);
    return {omega_dst, v_dst};
  }
  // A force carried into the destination frame: the dual of a motion's
  // transform.
  //
  // f: the force, in the source frame.
  // Returns: it in the destination frame.
  // Example: auto f_parent = parent_from_child.Apply(f_child);
  constexpr SpatialForce<T> Apply(const SpatialForce<T>& f) const {
    Vector3 f_dst = rotation_.Rotate(f.Linear());
    Vector3 tau_dst = rotation_.Rotate(f.Angular()) + translation_.Cross(f_dst);
    return {tau_dst, f_dst};
  }
  // A rigid-body inertia carried into the destination frame.
  //
  // i: the inertia, in the source frame.
  // Returns: it in the destination frame.
  // Example: auto i_parent = parent_from_child.Apply(i_child);
  constexpr Inertia<T> Apply(const Inertia<T>& i) const {
    Vector3 h_dst = rotation_.Rotate(i.H()) + translation_ * i.Mass();
    math::Matrix3x3<T> r = rotation_.ToRotationMatrix();
    math::Matrix3x3<T> rotated_h_skew = r * i.H().Skew() * r.Transpose();
    math::Matrix3x3<T> translation_skew = translation_.Skew();
    math::Matrix3x3<T> i_dst = r * i.RotationalMatrix() * r.Transpose() +
                               h_dst.Skew() * translation_skew.Transpose() -
                               translation_skew * rotated_h_skew;
    return {i.Mass(), h_dst, i_dst};
  }
  // An articulated inertia carried into the destination frame (X I X^T).
  //
  // i: the inertia, in the source frame.
  // Returns: it in the destination frame.
  // Example: auto i_parent = parent_from_child.Apply(i_a);
  constexpr InertiaOperator<T> Apply(const InertiaOperator<T>& i) const {
    return InertiaOperator<T>(Apply(i.AsMatrix()));
  }

 private:
  // A 3x3 block of a 6x6 operator.
  //
  // m: the operator.
  // row, col: the block's first row and column, each 0 or 3.
  // Returns: a copy of the block.
  // Example: auto c = Block(m, 3, 0);
  static constexpr math::Matrix3x3<T> Block(
      const math::Matrix6x6<T>& m, std::size_t row, std::size_t col
  ) {
    math::Matrix3x3<T> block;
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        block(i, j) = m(row + i, col + j);
      }
    }
    return block;
  }

  // t^ y: this translation crossed with each column of y.
  //
  // y: the 3x3 matrix.
  // Returns: t^ y.
  // Example: auto p = r * Block(m, 0, 0) + CrossColumns(rc);
  constexpr math::Matrix3x3<T> CrossColumns(const math::Matrix3x3<T>& y) const {
    math::Matrix3x3<T> result;
    for (std::size_t j = 0; j < 3; ++j) {
      const Vector3 column =
          translation_.Cross(Vector3(y(0, j), y(1, j), y(2, j)));
      result(0, j) = column.X();
      result(1, j) = column.Y();
      result(2, j) = column.Z();
    }
    return result;
  }

  // y t^T: since t^T = -t^, row i is this translation crossed with row i
  // of y.
  //
  // y: the 3x3 matrix.
  // Returns: y t^T.
  // Example: auto top_left = p * r_t + CrossRows(top_right);
  constexpr math::Matrix3x3<T> CrossRows(const math::Matrix3x3<T>& y) const {
    math::Matrix3x3<T> result;
    for (std::size_t i = 0; i < 3; ++i) {
      const Vector3 row =
          translation_.Cross(Vector3(y(i, 0), y(i, 1), y(i, 2)));
      result(i, 0) = row.X();
      result(i, 1) = row.Y();
      result(i, 2) = row.Z();
    }
    return result;
  }

  Vector3 translation_;  // the source origin, in the destination, m
  Quaternion rotation_;  // the source frame's orientation
};

}  // namespace achilles::domain::spatial
