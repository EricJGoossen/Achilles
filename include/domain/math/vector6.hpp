// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A 6-vector: the storage under every spatial vector.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <xsimd/xsimd.hpp>

#include "matrix.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::math {

// A 6-vector of T, a scalar or a batch: the storage under every spatial
// vector (Dual), and a joint's generalized coordinates. Its components are A
// to F, which Dual names roll, pitch, yaw, x, y, z.
// Example: Vector6<float> qd(0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F);
template <util::ArithmeticLike T>
class Vector6 {
  using Mask = decltype(std::declval<T>() == std::declval<T>());

 public:
  using ScalarType = T;

  constexpr Vector6() : data_() {}
  constexpr explicit Vector6(const Matrix<T, 6, 1>& data) : data_(data) {}
  constexpr Vector6(T a, T b, T c, T d, T e, T f) : data_(a, b, c, d, e, f) {}

  static constexpr Vector6 Zero() { return Vector6{}; }
  constexpr Vector6& SetZero() {
    data_.SetZero();
    return *this;
  }
  static constexpr Vector6 PaddingSeed() { return Zero(); }

  static constexpr Vector6 UnitA() {
    return Vector6(T{1}, T{0}, T{0}, T{0}, T{0}, T{0});
  }
  static constexpr Vector6 UnitB() {
    return Vector6(T{0}, T{1}, T{0}, T{0}, T{0}, T{0});
  }
  static constexpr Vector6 UnitC() {
    return Vector6(T{0}, T{0}, T{1}, T{0}, T{0}, T{0});
  }
  static constexpr Vector6 UnitD() {
    return Vector6(T{0}, T{0}, T{0}, T{1}, T{0}, T{0});
  }
  static constexpr Vector6 UnitE() {
    return Vector6(T{0}, T{0}, T{0}, T{0}, T{1}, T{0});
  }
  static constexpr Vector6 UnitF() {
    return Vector6(T{0}, T{0}, T{0}, T{0}, T{0}, T{1});
  }
  static constexpr Vector6 Ones() { return Vector6(Matrix<T, 6, 1>::Ones()); }

  // Access
  constexpr std::tuple<T, T, T, T, T, T> ToTuple() const {
    return std::make_tuple(A(), B(), C(), D(), E(), F());
  }
  constexpr T A() const { return data_[0]; }
  constexpr T B() const { return data_[1]; }
  constexpr T C() const { return data_[2]; }
  constexpr T D() const { return data_[3]; }
  constexpr T E() const { return data_[4]; }
  constexpr T F() const { return data_[5]; }
  constexpr T operator[](std::size_t i) const { return data_[i]; }
  constexpr const Matrix<T, 6, 1>& AsMatrix() const { return data_; }

  // Comparison
  friend constexpr Mask operator==(const Vector6& a, const Vector6& b) {
    return a.data_ == b.data_;
  }
  friend constexpr Mask operator!=(const Vector6& a, const Vector6& b) {
    return a.data_ != b.data_;
  }
  // Whether this is within `epsilon` of `other`, component by component.
  //
  // other: the vector to compare with.
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where every component is within epsilon.
  // Example: EXPECT_TRUE(util::AllTrue(v.IsApprox(expected)));
  constexpr Mask IsApprox(const Vector6& other, float epsilon = 1e-5) const {
    return data_.IsApprox(other.data_, epsilon);
  }
  constexpr Mask IsZero(float epsilon = 1e-8) const {
    return data_.IsZero(epsilon);
  }

  // Elementwise Arithmetic
  constexpr Vector6 operator+(const Vector6<T>& other) const {
    return Vector6(data_ + other.data_);
  }
  constexpr Vector6 operator-(const Vector6<T>& other) const {
    return Vector6(data_ - other.data_);
  }
  constexpr Vector6 operator-() const { return Vector6(-data_); }
  constexpr Vector6& NegateInPlace() {
    data_.NegateInPlace();
    return *this;
  }
  constexpr Vector6& operator+=(const Vector6& other) {
    data_ += other.data_;
    return *this;
  }
  constexpr Vector6& operator-=(const Vector6& other) {
    data_ -= other.data_;
    return *this;
  }

  // Scalar Algebra
  constexpr Vector6 operator*(T scalar) const {
    return Vector6(data_ * scalar);
  }
  friend constexpr Vector6 operator*(T scalar, const Vector6& v) {
    return v * scalar;
  }
  constexpr Vector6 operator/(T scalar) const {
    return Vector6(data_ / scalar);
  }
  constexpr Vector6& operator*=(T scalar) {
    data_ *= scalar;
    return *this;
  }
  constexpr Vector6& operator/=(T scalar) {
    data_ /= scalar;
    return *this;
  }

  // Products
  constexpr T Dot(const Vector6& other) const { return data_.Dot(other.data_); }
  friend constexpr Vector6 operator*(
      const Matrix<T, 6, 6>& m, const Vector6& v
  ) {
    return Vector6(m * v.AsMatrix());
  }

  // Norms
  constexpr T Norm() const { return data_.Norm(); }
  constexpr T SquaredNorm() const { return data_.NormSquared(); }
  constexpr Vector6 Normalize() const { return Vector6(data_.Normalize()); }
  constexpr Vector6& NormalizeInPlace() {
    data_.NormalizeInPlace();
    return *this;
  }

  // This vector's component along `other`: zero where `other` is.
  //
  // other: the direction to project onto, any length.
  // Returns: the projection.
  // Example: Vector6<float> along = v.ProjectOnto(axis);
  constexpr Vector6 ProjectOnto(const Vector6& other) const {
    T sq = other.SquaredNorm();
    return util::Select(sq > T{0}, other * (Dot(other) / sq), Vector6::Zero());
  }

  // Linear interpolation from `a` to `b`.
  //
  // a: the value at t = 0.
  // b: the value at t = 1.
  // t: how far along.
  // Returns: a + (b - a) t.
  // Example: Vector6<float> mid = Vector6<float>::Lerp(a, b, 0.5F);
  static constexpr Vector6 Lerp(const Vector6& a, const Vector6& b, T t) {
    return a + (b - a) * t;
  }

  // Printing
  friend std::ostream& operator<<(std::ostream& os, const math::Vector6<T>& v) {
    os << "Vector6(" << v.A() << ", " << v.B() << ", " << v.C() << ", " << v.D()
       << ", " << v.E() << ", " << v.F() << ")";
    return os;
  }

 private:
  Matrix<T, 6, 1> data_;  // A to F
};

}  // namespace achilles::domain::math
