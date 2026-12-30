// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// One value per instance, as a field type.

#pragma once

#include <cstdint>
#include <ostream>
#include <tuple>
#include <xsimd/xsimd.hpp>

#include "util/simd_ops.hpp"

namespace achilles::domain::math {

// One value per instance, as a field type in its own right: what a quantity
// with no further structure (a margin, a radius, a row index) is stored and
// handed to an Op as, rather than a 1x1 Matrix. T may be an integer.
// Example: Scalar<float> margin(0.005F);
template <util::ArithmeticLike T>
class Scalar {
  using Mask = decltype(std::declval<T>() == std::declval<T>());

 public:
  using ScalarType = T;

  constexpr Scalar() : value_() {}
  constexpr explicit Scalar(T value) : value_(value) {}

  static constexpr Scalar Zero() { return Scalar{}; }
  constexpr Scalar& SetZero() {
    value_ = T{0};
    return *this;
  }
  static constexpr Scalar PaddingSeed() { return Zero(); }

  // Access
  constexpr std::tuple<T> ToTuple() const { return std::make_tuple(value_); }
  constexpr T Value() const { return value_; }

  // Comparison
  friend constexpr Mask operator==(const Scalar& a, const Scalar& b) {
    return a.value_ == b.value_;
  }
  friend constexpr Mask operator!=(const Scalar& a, const Scalar& b) {
    return a.value_ != b.value_;
  }
  friend constexpr Mask operator<(const Scalar& a, const Scalar& b) {
    return a.value_ < b.value_;
  }
  friend constexpr Mask operator<=(const Scalar& a, const Scalar& b) {
    return a.value_ <= b.value_;
  }
  friend constexpr Mask operator>(const Scalar& a, const Scalar& b) {
    return a.value_ > b.value_;
  }
  friend constexpr Mask operator>=(const Scalar& a, const Scalar& b) {
    return a.value_ >= b.value_;
  }

  // Arithmetic
  constexpr Scalar operator+(const Scalar& other) const {
    return Scalar(value_ + other.value_);
  }
  constexpr Scalar operator-(const Scalar& other) const {
    return Scalar(value_ - other.value_);
  }
  constexpr Scalar operator*(const Scalar& other) const {
    return Scalar(value_ * other.value_);
  }
  constexpr Scalar operator/(const Scalar& other) const {
    return Scalar(value_ / other.value_);
  }
  constexpr Scalar operator-() const { return Scalar(-value_); }
  constexpr Scalar& operator+=(const Scalar& other) {
    value_ += other.value_;
    return *this;
  }
  constexpr Scalar& operator-=(const Scalar& other) {
    value_ -= other.value_;
    return *this;
  }
  constexpr Scalar& operator*=(const Scalar& other) {
    value_ *= other.value_;
    return *this;
  }
  constexpr Scalar& operator/=(const Scalar& other) {
    value_ /= other.value_;
    return *this;
  }

  // Printing
  friend std::ostream& operator<<(std::ostream& os, const Scalar& s) {
    os << "Scalar(" << s.value_ << ")";
    return os;
  }

 private:
  T value_;  // the value
};

}  // namespace achilles::domain::math
