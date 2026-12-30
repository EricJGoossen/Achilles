// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Spatial vectors: velocity, acceleration, momentum, force.

#pragma once

#include <array>
#include <cstddef>
#include <utility>

#include "domain/math/matrix.hpp"
#include "domain/math/vector3.hpp"
#include "domain/math/vector6.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::spatial {

// The shared shape of every spatial vector: six components, angular first
// (roll, pitch, yaw), then linear (x, y, z), over T, a scalar or a batch.
// DerivedT is the CRTP subclass, so arithmetic returns that type and two
// different spatial quantities never mix by accident.
// Example: SpatialVelocity<float> v(omega, linear);
template <template <typename> class DerivedT, util::ArithmeticLike T>
class Dual {
  using Mask = decltype(std::declval<T>() == std::declval<T>());
  using Derived = DerivedT<T>;

 public:
  using ScalarType = T;

  constexpr Dual() : data_() {}
  constexpr explicit Dual(const math::Vector6<T>& data) : data_(data) {}
  // All six components, angular first.
  //
  // roll: angular about x.
  // pitch: angular about y.
  // yaw: angular about z.
  // x: linear along x.
  // y: linear along y.
  // z: linear along z.
  // Example: SpatialVelocity<float> v(0, 0, 1, 0, 0, 0);
  constexpr Dual(T roll, T pitch, T yaw, T x, T y, T z)
      : data_(roll, pitch, yaw, x, y, z) {}
  // The angular half, then the linear half.
  //
  // angular: roll, pitch, yaw.
  // linear: x, y, z.
  // Example: SpatialForce<float> f(torque, force);
  constexpr Dual(
      const math::Vector3<T>& angular, const math::Vector3<T>& linear
  )
      : data_(
            angular.X(),
            angular.Y(),
            angular.Z(),
            linear.X(),
            linear.Y(),
            linear.Z()
        ) {}

  static constexpr Derived Zero() { return Derived{}; }
  constexpr Derived& SetZero() {
    data_.SetZero();
    return static_cast<Derived&>(*this);
  }

  static constexpr Derived UnitRoll() {
    return Derived(math::Vector6<T>::UnitA());
  }
  static constexpr Derived UnitPitch() {
    return Derived(math::Vector6<T>::UnitB());
  }
  static constexpr Derived UnitYaw() {
    return Derived(math::Vector6<T>::UnitC());
  }
  static constexpr Derived UnitX() {
    return Derived(math::Vector6<T>::UnitD());
  }
  static constexpr Derived UnitY() {
    return Derived(math::Vector6<T>::UnitE());
  }
  static constexpr Derived UnitZ() {
    return Derived(math::Vector6<T>::UnitF());
  }
  static constexpr Derived Ones() { return Derived(math::Vector6<T>::Ones()); }

  static constexpr Derived PaddingSeed() { return Zero(); }

  // Access
  constexpr std::tuple<math::Vector6<T>> ToTuple() const {
    return std::make_tuple(data_);
  }
  constexpr T Roll() const { return data_.A(); }
  constexpr T Pitch() const { return data_.B(); }
  constexpr T Yaw() const { return data_.C(); }
  constexpr T X() const { return data_.D(); }
  constexpr T Y() const { return data_.E(); }
  constexpr T Z() const { return data_.F(); }
  constexpr math::Vector3<T> Linear() const {
    return math::Vector3<T>(X(), Y(), Z());
  }
  constexpr math::Vector3<T> Angular() const {
    return math::Vector3<T>(Roll(), Pitch(), Yaw());
  }
  constexpr T operator[](std::size_t i) const { return data_[i]; }
  constexpr const math::Vector6<T>& AsVector6() const { return data_; }
  constexpr const math::Matrix<T, 6, 1>& AsMatrix() const {
    return data_.AsMatrix();
  }

  // The same six components as another spatial quantity: an explicit
  // reinterpretation, such as S's column as a velocity.
  //
  // OtherDerivedT: the spatial type to read it as.
  // Returns: the same components, retyped.
  // Example: auto f = momentum.As<SpatialForce>();
  template <template <typename> class OtherDerivedT>
  constexpr OtherDerivedT<T> As() const {
    return OtherDerivedT<T>(data_);
  }

  // Comparison
  friend constexpr Mask operator==(const Derived& a, const Derived& b) {
    return a.data_ == b.data_;
  }
  friend constexpr Mask operator!=(const Derived& a, const Derived& b) {
    return a.data_ != b.data_;
  }
  // Whether every component is within `epsilon` of `other`'s.
  //
  // other: the vector to compare with.
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where every component is within epsilon.
  // Example: EXPECT_TRUE(util::AllTrue(v.IsApprox(expected)));
  constexpr Mask IsApprox(const Derived& other, float epsilon = 1e-5) const {
    return data_.IsApprox(other.data_, epsilon);
  }
  constexpr Mask IsZero(float epsilon = 1e-8) const {
    return data_.IsZero(epsilon);
  }

  // Elementwise Arithmetic
  constexpr Derived operator+(const Derived& other) const {
    return Derived(data_ + other.data_);
  }
  constexpr Derived operator-(const Derived& other) const {
    return Derived(data_ - other.data_);
  }
  constexpr Derived operator-() const { return Derived(-data_); }
  constexpr Derived& NegateInPlace() {
    data_.NegateInPlace();
    return static_cast<Derived&>(*this);
  }
  constexpr Derived& operator+=(const Derived& other) {
    data_ += other.data_;
    return static_cast<Derived&>(*this);
  }
  constexpr Derived& operator-=(const Derived& other) {
    data_ -= other.data_;
    return static_cast<Derived&>(*this);
  }

  // Scalar Algebra
  constexpr Derived operator*(T scalar) const {
    return Derived(data_ * scalar);
  }
  friend constexpr Derived operator*(T scalar, const Derived& v) {
    return v * scalar;
  }
  constexpr Derived operator/(T scalar) const {
    return Derived(data_ / scalar);
  }
  constexpr Derived& operator*=(T scalar) {
    data_ *= scalar;
    return static_cast<Derived&>(*this);
  }
  constexpr Derived& operator/=(T scalar) {
    data_ /= scalar;
    return static_cast<Derived&>(*this);
  }

  // Products
  constexpr T Dot(const Derived& other) const { return data_.Dot(other.data_); }
  friend constexpr Derived operator*(
      const math::Matrix6x6<T>& m, const Derived& v
  ) {
    return Derived(math::Vector6<T>(m * v.AsMatrix()));
  }

  // Norms
  constexpr T Norm() const { return data_.Norm(); }
  constexpr T SquaredNorm() const { return data_.SquaredNorm(); }
  constexpr Derived Normalize() const { return Derived(data_.Normalize()); }
  constexpr Derived& NormalizeInPlace() {
    data_.NormalizeInPlace();
    return static_cast<Derived&>(*this);
  }

  // This vector's component along `other`, over all six components.
  //
  // other: the direction to project onto, any length.
  // Returns: the projection.
  // Example: auto along = v.ProjectOnto(axis);
  constexpr Derived ProjectOnto(const Derived& other) const {
    T sq = other.SquaredNorm();
    return util::Select(sq > T{0}, other * (Dot(other) / sq), Derived::Zero());
  }

  // Linear interpolation from `a` to `b`.
  //
  // a: the value at t = 0.
  // b: the value at t = 1.
  // t: how far along.
  // Returns: a + (b - a) t.
  // Example: auto mid = SpatialVelocity<float>::Lerp(a, b, 0.5F);
  static constexpr Derived Lerp(const Derived& a, const Derived& b, T t) {
    return a + (b - a) * t;
  }

  // Printing
  friend std::ostream& operator<<(
      std::ostream& os, const spatial::Dual<DerivedT, T>& d
  ) {
    os << "Dual(" << d.Linear() << ", " << d.Angular() << ")";
    return os;
  }

 private:
  math::Vector6<T> data_;  // roll, pitch, yaw, x, y, z
};

// The spatial types, declared ahead of the operators between them.
template <util::ArithmeticLike T>
class SpatialVector;
template <util::ArithmeticLike T>
class SpatialVelocity;
template <util::ArithmeticLike T>
class SpatialAcceleration;
template <util::ArithmeticLike T>
class SpatialMomentum;
template <util::ArithmeticLike T>
class SpatialForce;

// A rotation vector and a translation, as one spatial vector.
// Example: SpatialPosition<float> p(theta, offset);
template <util::ArithmeticLike T>
class SpatialPosition : public Dual<SpatialPosition, T> {
 public:
  using Dual<SpatialPosition, T>::Dual;
};

// A body's spatial velocity (twist): angular, then linear.
// Example: SpatialVelocity<float> v(omega, linear);
template <util::ArithmeticLike T>
class SpatialVelocity : public Dual<SpatialVelocity, T> {
 public:
  using Dual<SpatialVelocity, T>::Dual;

  // The spatial cross product for forces, v x* f: how a momentum carried along
  // by this velocity turns into force.
  //
  // f: the momentum.
  // Returns: v x* f.
  // Example: auto bias = v.CrossForce(inertia.Apply(v));
  constexpr SpatialForce<T> CrossForce(const SpatialMomentum<T>& f) const {
    return {
        this->Angular().Cross(f.Angular()) + this->Linear().Cross(f.Linear()),
        this->Angular().Cross(f.Linear())
    };
  }

  // The spatial cross product for motions, v x m: the acceleration from moving
  // `other` along with this velocity.
  //
  // other: the carried velocity.
  // Returns: this x other.
  // Example: auto c = v.Cross(s_qd);
  constexpr SpatialAcceleration<T> Cross(const SpatialVelocity& other) const {
    return {
        this->Angular().Cross(other.Angular()),
        this->Angular().Cross(other.Linear()) +
            this->Linear().Cross(other.Angular())
    };
  }
};

// A body's spatial acceleration: angular, then linear. A joint's generalized
// acceleration is one too.
// Example: SpatialAcceleration<float> a(alpha, linear);
template <util::ArithmeticLike T>
class SpatialAcceleration : public Dual<SpatialAcceleration, T> {
 public:
  using Dual<SpatialAcceleration, T>::Dual;

  // The velocity this acceleration adds over `dt`.
  //
  // dt: the interval, in s.
  // Returns: a * dt.
  // Example: qd += qdd.Integrate(dt);
  constexpr SpatialVelocity<T> Integrate(T dt) const {
    return SpatialVelocity<T>(this->AsVector6() * dt);
  }
};

// A body's spatial momentum: angular, then linear.
// Example: SpatialMomentum<float> h = inertia.Apply(v);
template <util::ArithmeticLike T>
class SpatialMomentum : public Dual<SpatialMomentum, T> {
 public:
  using Dual<SpatialMomentum, T>::Dual;
};

// A spatial force (wrench): torque, then force. A joint's generalized force is
// one too.
// Example: SpatialForce<float> f(torque, force);
template <util::ArithmeticLike T>
class SpatialForce : public Dual<SpatialForce, T> {
 public:
  using Dual<SpatialForce, T>::Dual;
  using Dual<SpatialForce, T>::Dot;

  // The power-like pairing of a force with an acceleration.
  //
  // a: the acceleration.
  // Returns: f . a.
  // Example: T u = f.Dot(a);
  constexpr T Dot(const spatial::SpatialAcceleration<T>& a) const {
    return this->AsVector6().Dot(a.AsVector6());
  }
};

// The first row of a motion subspace's angular block (roll, pitch, yaw):
// Dual's row order is angular first.
inline constexpr std::size_t kAngularRows = 0;
// The first row of a motion subspace's linear block (x, y, z).
inline constexpr std::size_t kLinearRows = 3;

// How much each of a joint's generalized coordinates moves along `axis`,
// within S's angular or linear block: the columns of S projected on the axis.
// An effort along the axis enters coordinate k as effort * weight_k (S^T e).
//
// T: the scalar.
// subspace: the joint's motion subspace S.
// axis: a unit direction, in the joint's frame.
// first_row: kAngularRows or kLinearRows.
// Returns: weight_k = sum_i S(first_row + i, k) axis_i, per coordinate.
// Example: auto w = AxisWeights(s, axis, kAngularRows);
template <typename T>
constexpr std::array<T, 6> AxisWeights(
    const math::Matrix<T, 6, 6>& subspace,
    const math::Vector3<T>& axis,
    std::size_t first_row
) {
  std::array<T, 6> weights{};
  for (std::size_t k = 0; k < 6; ++k) {
    for (std::size_t i = 0; i < 3; ++i) {
      weights[k] += subspace(first_row + i, k) * axis[i];
    }
  }
  return weights;
}

}  // namespace achilles::domain::spatial
