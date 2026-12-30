// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A 3-vector.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <xsimd/xsimd.hpp>

#include "matrix.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::math {

// A 3-vector of T, a scalar or a batch: a position, direction, angular or
// linear rate. Comparisons give masks, so they work per lane.
// Example: Vector3<float> g(0.0F, 0.0F, -9.81F);
template <util::ArithmeticLike T>
class Vector3 {
  using Mask = decltype(std::declval<T>() == std::declval<T>());

 public:
  using ScalarType = T;

  constexpr Vector3() : data_() {}
  constexpr explicit Vector3(const Matrix<T, 3, 1>& data) : data_(data) {}
  constexpr Vector3(T x, T y, T z) : data_(x, y, z) {}

  static constexpr Vector3 Zero() { return Vector3{}; }
  constexpr Vector3& SetZero() {
    data_.SetZero();
    return *this;
  }
  // The vector whose Skew() is `skew`.
  //
  // skew: a skew-symmetric matrix.
  // Returns: (skew(2,1), skew(0,2), skew(1,0)).
  // Example: Vector3<float> w = Vector3<float>::FromSkew(w_hat);
  static constexpr Vector3 FromSkew(const Matrix<T, 3, 3>& skew) {
    return Vector3(skew(2, 1), skew(0, 2), skew(1, 0));
  }
  static constexpr Vector3 PaddingSeed() { return Zero(); }

  static constexpr Vector3 UnitX() { return Vector3(T{1}, T{0}, T{0}); }
  static constexpr Vector3 UnitY() { return Vector3(T{0}, T{1}, T{0}); }
  static constexpr Vector3 UnitZ() { return Vector3(T{0}, T{0}, T{1}); }
  static constexpr Vector3 Ones() { return Vector3(Matrix<T, 3, 1>::Ones()); }

  // Access
  constexpr std::tuple<T, T, T> ToTuple() const {
    return std::make_tuple(X(), Y(), Z());
  }
  constexpr T X() const { return data_[0]; }
  constexpr T Y() const { return data_[1]; }
  constexpr T Z() const { return data_[2]; }
  constexpr T operator[](std::size_t i) const { return data_[i]; }
  constexpr const Matrix<T, 3, 1>& AsMatrix() const { return data_; }

  // Comparison
  friend constexpr Mask operator==(const Vector3& a, const Vector3& b) {
    return a.data_ == b.data_;
  }
  friend constexpr Mask operator!=(const Vector3& a, const Vector3& b) {
    return a.data_ != b.data_;
  }
  // Whether this is within `epsilon` of `other`, component by component.
  //
  // other: the vector to compare with.
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where every component is within epsilon.
  // Example: EXPECT_TRUE(util::AllTrue(v.IsApprox(expected)));
  constexpr Mask IsApprox(const Vector3& other, float epsilon = 1e-5F) const {
    return data_.IsApprox(other.data_, epsilon);
  }
  constexpr Mask IsZero(float epsilon = 1e-8F) const {
    return data_.IsZero(epsilon);
  }

  // Elementwise Arithmetic
  constexpr Vector3 operator+(const Vector3<T>& other) const {
    return Vector3(data_ + other.data_);
  }
  constexpr Vector3 operator-(const Vector3<T>& other) const {
    return Vector3(data_ - other.data_);
  }
  constexpr Vector3 operator-() const { return Vector3(-data_); }
  constexpr Vector3& NegateInPlace() {
    data_.NegateInPlace();
    return *this;
  }
  constexpr Vector3& operator+=(const Vector3& other) {
    data_ += other.data_;
    return *this;
  }
  constexpr Vector3& operator-=(const Vector3& other) {
    data_ -= other.data_;
    return *this;
  }

  // Scalar Algebra
  constexpr Vector3 operator*(T scalar) const {
    return Vector3(data_ * scalar);
  }
  friend constexpr Vector3 operator*(T scalar, const Vector3& v) {
    return v * scalar;
  }
  constexpr Vector3 operator/(T scalar) const {
    return Vector3(data_ / scalar);
  }
  constexpr Vector3& operator*=(T scalar) {
    data_ *= scalar;
    return *this;
  }
  constexpr Vector3& operator/=(T scalar) {
    data_ /= scalar;
    return *this;
  }

  // Products
  constexpr T Dot(const Vector3& other) const { return data_.Dot(other.data_); }
  // The cross product.
  //
  // other: the right-hand side.
  // Returns: this x other.
  // Example: Vector3<float> n = a.Cross(b);
  constexpr Vector3 Cross(const Vector3& other) const {
    return Vector3(
        Y() * other.Z() - Z() * other.Y(),
        Z() * other.X() - X() * other.Z(),
        X() * other.Y() - Y() * other.X()
    );
  }
  friend constexpr Vector3 operator*(
      const Matrix<T, 3, 3>& m, const Vector3& v
  ) {
    return Vector3(m * v.AsMatrix());
  }

  // Norms
  constexpr T Norm() const { return data_.Norm(); }
  constexpr T SquaredNorm() const { return data_.NormSquared(); }
  constexpr Vector3 Normalize() const { return Vector3(data_.Normalize()); }
  constexpr Vector3& NormalizeInPlace() {
    data_.NormalizeInPlace();
    return *this;
  }

  // The angle between this and `other`, branch-free: 0 where either is zero.
  //
  // other: the other vector.
  // Returns: the angle, in rad in [0, pi].
  // Example: float theta = a.AngleTo(b);
  constexpr T AngleTo(const Vector3& other) const {
    using std::acos;
    using xsimd::acos;

    T denom = Norm() * other.Norm();
    T safe_denom = util::Select(denom > T{0}, denom, T{1});
    T cosine = xsimd::min(xsimd::max(Dot(other) / safe_denom, T{-1}), T{1});
    return util::Select(denom > T{0}, acos(cosine), T{0});
  }
  // This vector's component along `other`: zero where `other` is.
  //
  // other: the direction to project onto, any length.
  // Returns: the projection.
  // Example: Vector3<float> along = v.ProjectOnto(axis);
  constexpr Vector3 ProjectOnto(const Vector3& other) const {
    T sq = other.SquaredNorm();
    return xsimd::select(sq > T{0}, other * (Dot(other) / sq), Vector3::Zero());
  }
  // The skew-symmetric matrix [v]x, so that Skew() * w == Cross(w).
  //
  // Returns: [v]x.
  // Example: Matrix<float, 3, 3> w_hat = w.Skew();
  constexpr Matrix<T, 3, 3> Skew() const {
    return Matrix<T, 3, 3>(T{0}, -Z(), Y(), Z(), T{0}, -X(), -Y(), X(), T{0});
  }

  // Elementwise bounds
  constexpr Vector3 Min(const Vector3& other) const {
    return Vector3(data_.Min(other.data_));
  }
  constexpr Vector3 Max(const Vector3& other) const {
    return Vector3(data_.Max(other.data_));
  }
  constexpr Vector3 Clamp(const Vector3& lo, const Vector3& hi) const {
    return Vector3(data_.Clamp(lo.data_, hi.data_));
  }
  constexpr Vector3 Abs() const { return Vector3(data_.Abs()); }

  // Per-lane choice between two vectors, elementwise
  static constexpr Vector3 Select(
      const Mask& mask, const Vector3& if_true, const Vector3& if_false
  ) {
    return Vector3(Matrix<T, 3, 1>::Select(mask, if_true.data_, if_false.data_)
    );
  }

  // Linear interpolation from `a` to `b`.
  //
  // a: the value at t = 0.
  // b: the value at t = 1.
  // t: how far along.
  // Returns: a + (b - a) t.
  // Example: Vector3<float> mid = Vector3<float>::Lerp(a, b, 0.5F);
  static constexpr Vector3 Lerp(const Vector3& a, const Vector3& b, T t) {
    return a + (b - a) * t;
  }

  // Printing
  friend std::ostream& operator<<(std::ostream& os, const math::Vector3<T>& v) {
    os << "Vector3(" << v.X() << ", " << v.Y() << ", " << v.Z() << ")";
    return os;
  }

 private:
  Matrix<T, 3, 1> data_;  // x, y, z
};

}  // namespace achilles::domain::math
