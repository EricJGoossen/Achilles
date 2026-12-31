// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Rigid-body and articulated inertia.

#pragma once

#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <type_traits>
#include <utility>

#include "domain/math/activation_mask.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/vector3.hpp"
#include "dual.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::spatial {

// A 6x6 spatial inertia operator, or its inverse (InertiaOperator below).
template <util::ArithmeticLike T, bool Inverted = false>
class InertiaOperator;

// A rigid body's spatial inertia, stored sparsely: its mass, its first mass
// moment h (mass times the center of mass), and its rotational inertia about
// its own origin, over T, a scalar or a batch. Built only physically valid.
// Example: Inertia<float> body(1.0F, h, 0.1F, 0.1F, 0.1F, 0, 0, 0);
template <util::ArithmeticLike T>
class Inertia {
  constexpr static std::size_t kNumInertiaElements = 6;
  using Mask = decltype(std::declval<T>() == std::declval<T>());
  using Vector3 = math::Vector3<T>;
  using Matrix3x3 = math::Matrix3x3<T>;
  using Matrix6x6 = math::Matrix6x6<T>;

 public:
  using ScalarType = T;

  // A body from its ten parameters.
  //
  // mass: in kg.
  // h: mass times the center of mass, in kg m.
  // Ixx: rotational inertia about the origin, in kg m^2, as are the rest.
  // Iyy: about y.
  // Izz: about z.
  // Ixy: the xy product.
  // Ixz: the xz product.
  // Iyz: the yz product.
  // Requires: a physically realizable body (IsPhysicallyValid).
  // Example: Inertia<float> body(1.0F, h, 0.1F, 0.1F, 0.1F, 0, 0, 0);
  constexpr Inertia() : mass_(), h_(), inertias_() {}
  constexpr Inertia(
      T mass, const Vector3& h, T Ixx, T Iyy, T Izz, T Ixy, T Ixz, T Iyz
  )
      : mass_(mass), h_(h), inertias_{Ixx, Ixy, Ixz, Iyy, Iyz, Izz} {
    assert(
        util::AllTrue(IsPhysicallyValid()) &&
        "Inertia parameters do not correspond to a physically realizable "
        "rigid body"
    );
  }

  // A body from its mass, h and rotational inertia matrix.
  //
  // mass: in kg.
  // h: mass times the center of mass, in kg m.
  // i: the rotational inertia about the origin, in kg m^2.
  // Requires: `i` symmetric, and a physically realizable body.
  // Example: Inertia<float> body(mass, h, i_origin);
  constexpr Inertia(T mass, const Vector3& h, const Matrix3x3& i)
      : mass_(mass),
        h_(h),
        inertias_{i(0, 0), i(0, 1), i(0, 2), i(1, 1), i(1, 2), i(2, 2)} {
    assert(
        !util::AnyTrue(i(0, 1) != i(1, 0)) &&
        !util::AnyTrue(i(0, 2) != i(2, 0)) &&
        !util::AnyTrue(i(1, 2) != i(2, 1)) && "Inertia matrix must be symmetric"
    );
    assert(
        util::AllTrue(IsPhysicallyValid()) &&
        "Inertia parameters do not correspond to a physically realizable "
        "rigid body"
    );
  }

  // Static Constructors
  static constexpr Inertia Zero() { return {}; }
  constexpr Inertia& SetZero() {
    mass_ = T{0};
    h_ = Vector3::Zero();
    inertias_ = std::array<T, kNumInertiaElements>{};
    return *this;
  }
  static constexpr Inertia Identity() {
    return {T{1}, Vector3::Zero(), T{1}, T{1}, T{1}, T{0}, T{0}, T{0}};
  }
  constexpr Inertia& SetIdentity() {
    mass_ = T{1};
    h_ = Vector3::Zero();
    inertias_ =
        std::array<T, kNumInertiaElements>{T{1}, T{0}, T{0}, T{1}, T{0}, T{1}};
    return *this;
  }
  static constexpr Inertia PaddingSeed() { return Identity(); }

  // Access
  constexpr std::tuple<T, Vector3, T, T, T, T, T, T> ToTuple() const {
    return std::make_tuple(
        Mass(), H(), Ixx(), Iyy(), Izz(), Ixy(), Ixz(), Iyz()
    );
  }
  constexpr T Mass() const { return mass_; }
  constexpr Vector3 H() const { return h_; }
  constexpr T Ixx() const { return inertias_[0]; }
  constexpr T Ixy() const { return inertias_[1]; }
  constexpr T Ixz() const { return inertias_[2]; }
  constexpr T Iyy() const { return inertias_[3]; }
  constexpr T Iyz() const { return inertias_[4]; }
  constexpr T Izz() const { return inertias_[5]; }
  // The dense 6x6 spatial inertia matrix.
  //
  // Returns: [I, h x; -h x, m 1] in angular-first order.
  // Example: auto m = inertia.AsMatrix();
  constexpr Matrix6x6 AsMatrix() const {
    Matrix6x6 result;
    result.SetSubmatrix(0, 0, RotationalMatrix());
    result.SetSubmatrix(0, 3, h_.Skew());
    result.SetSubmatrix(3, 0, h_.Skew().TransposeInPlace());
    result.SetSubmatrix(3, 3, mass_ * Matrix3x3::Identity());
    return result;
  }
  // The rotational inertia about the origin, as a symmetric 3x3 matrix.
  //
  // Returns: I_o, in kg m^2.
  // Example: auto i_o = inertia.RotationalMatrix();
  constexpr Matrix3x3 RotationalMatrix() const {
    // clang-format off
        return Matrix3x3{
            inertias_[0], inertias_[1], inertias_[2],
            inertias_[1], inertias_[3], inertias_[4],
            inertias_[2], inertias_[4], inertias_[5]
        };
    // clang-format on
  }
  // The same inertia as a dense articulated operator, to accumulate into.
  //
  // Returns: the operator.
  // Example: InertiaOperator<float> i_a = inertia.AsArticulated();
  constexpr InertiaOperator<T> AsArticulated() const {
    return InertiaOperator<T>(AsMatrix());
  };

  // Comparison
  friend constexpr Mask operator==(const Inertia& a, const Inertia& b) {
    Mask result = (a.mass_ == b.mass_);
    result = result & (a.h_ == b.h_);
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      result = result & (a.inertias_[i] == b.inertias_[i]);
    }
    return result;
  }
  friend constexpr Mask operator!=(const Inertia& a, const Inertia& b) {
    return !(a == b);
  }
  // Whether every parameter is within `epsilon` of `other`'s.
  //
  // other: the inertia to compare with.
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where every parameter is.
  // Example: EXPECT_TRUE(util::AllTrue(i.IsApprox(expected)));
  constexpr Mask IsApprox(const Inertia& other, float epsilon = 1e-5) const {
    using std::abs;
    using xsimd::abs;
    Mask result = abs(mass_ - other.mass_) <= epsilon;
    result = result & (h_.IsApprox(other.h_, epsilon));
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      result = result & (abs(inertias_[i] - other.inertias_[i]) <= epsilon);
    }
    return result;
  }
  // Whether every parameter is within `epsilon` of zero.
  //
  // epsilon: the largest magnitude allowed.
  // Returns: a mask, set where every parameter is.
  // Example: if (util::AllTrue(i.IsZero())) { ... }
  constexpr Mask IsZero(float epsilon = 1e-8) const {
    return this->IsApprox(Inertia::Zero(), epsilon);
  }

  // Elementwise Arithmetic
  constexpr Inertia operator+(const Inertia& other) const {
    Inertia result;
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      result.inertias_[i] = inertias_[i] + other.inertias_[i];
    }
    result.mass_ = mass_ + other.mass_;
    result.h_ = h_ + other.h_;
    return result;
  }
  constexpr InertiaOperator<T> operator+(const InertiaOperator<T>& other
  ) const {
    return this->AsArticulated() += other;
  }
  constexpr Inertia operator-(const Inertia& other) const {
    Inertia result;
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      result.inertias_[i] = inertias_[i] - other.inertias_[i];
    }
    result.mass_ = mass_ - other.mass_;
    result.h_ = h_ - other.h_;

    assert(util::AllTrue(result.mass_ >= T{0}));
    return result;
  }
  constexpr InertiaOperator<T> operator-(const InertiaOperator<T>& other
  ) const {
    return this->AsArticulated() -= other;
  }
  constexpr Inertia& operator+=(const Inertia& other) {
    mass_ += other.mass_;
    h_ += other.h_;
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      inertias_[i] += other.inertias_[i];
    }
    return *this;
  }
  constexpr Inertia& operator-=(const Inertia& other) {
    mass_ -= other.mass_;
    h_ -= other.h_;
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      inertias_[i] -= other.inertias_[i];
    }
    assert(util::AllTrue(mass_ >= T{0}));
    return *this;
  }

  // Scalar Algebra
  constexpr Inertia operator*(T scalar) const {
    assert(util::AllTrue(scalar > T{0}));
    Inertia result;
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      result.inertias_[i] = inertias_[i] * scalar;
    }
    result.mass_ = mass_ * scalar;
    result.h_ = h_ * scalar;
    return result;
  }
  constexpr Inertia operator/(T scalar) const {
    assert(util::AllTrue(scalar > T{0}));
    Inertia result;
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      result.inertias_[i] = inertias_[i] / scalar;
    }
    result.mass_ = mass_ / scalar;
    result.h_ = h_ / scalar;
    return result;
  }
  constexpr Inertia& operator*=(T scalar) {
    assert(util::AllTrue(scalar > T{0}));
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      inertias_[i] *= scalar;
    }
    mass_ *= scalar;
    h_ *= scalar;
    return *this;
  }
  constexpr Inertia& operator/=(T scalar) {
    assert(util::AllTrue(scalar > T{0}));
    for (std::size_t i = 0; i < kNumInertiaElements; i++) {
      inertias_[i] /= scalar;
    }
    mass_ /= scalar;
    h_ /= scalar;
    return *this;
  }

  // The momentum of the body moving at `v`.
  //
  // v: its velocity.
  // Returns: I v.
  // Example: auto h = inertia.Apply(v);
  constexpr SpatialMomentum<T> Apply(const SpatialVelocity<T>& v) const {
    Vector3 f = mass_ * v.Linear() + v.Angular().Cross(h_);
    Vector3 tau = RotationalMatrix() * v.Angular() + h_.Cross(v.Linear());
    return {tau, f};
  }
  // The force accelerating the body at `v`.
  //
  // v: its acceleration.
  // Returns: I a.
  // Example: auto f = inertia.Apply(a);
  constexpr SpatialForce<T> Apply(const SpatialAcceleration<T>& v) const {
    Vector3 f = mass_ * v.Linear() + v.Angular().Cross(h_);
    Vector3 tau = RotationalMatrix() * v.Angular() + h_.Cross(v.Linear());
    return {tau, f};
  }
  // The inverse spatial inertia, in closed form from the sparse parameters.
  //
  // Returns: I^-1.
  // Requires: a positive mass.
  // Example: auto i_inv = inertia.Inverse();
  constexpr InertiaOperator<T, true> Inverse() const {
    assert(util::AllTrue(mass_ > T{0}));

    Matrix6x6 mat;
    Matrix3x3 S = h_.Skew();
    T m_inv = T{1} / mass_;

    math::MatrixBlock<T, 3, 3> I_com_inv = mat.template Block<3, 3>(0, 0);
    I_com_inv = (RotationalMatrix() + m_inv * (S * S)).InverseInPlace();
    Matrix3x3 P_S = I_com_inv * S;

    mat.template Block<3, 3>(0, 3) = (T{-1} * m_inv) * P_S;
    mat.template Block<3, 3>(3, 0) = (T{-1} * m_inv) * P_S.Transpose();
    mat.template Block<3, 3>(3, 3) =
        m_inv * Matrix3x3::Identity() - (m_inv * m_inv) * (S * P_S);

    return InertiaOperator<T, true>(mat);
  }

  // Printing
  friend std::ostream& operator<<(
      std::ostream& os, const spatial::Inertia<T>& i
  ) {
    os << "Inertia(" << i.AsMatrix() << ")";
    return os;
  }

 private:
  // A symmetric 3x3 matrix's eigenvalues, in closed form and branch-free per
  // lane: an isotropic matrix, where the formula is 0/0, takes a safe divisor,
  // and a min/max sorting network orders them.
  //
  // A: the symmetric matrix.
  // Returns: its eigenvalues, ascending.
  // Example: auto eig = SymmetricEigenvalues(i_com);
  static constexpr std::array<T, 3> SymmetricEigenvalues(const Matrix3x3& A) {
    using std::sqrt, std::acos, std::cos, std::min, std::max;
    using xsimd::sqrt, xsimd::acos, xsimd::cos, xsimd::min, xsimd::max;

    T p1 = A(0, 1) * A(0, 1) + A(0, 2) * A(0, 2) + A(1, 2) * A(1, 2);
    T trace = A(0, 0) + A(1, 1) + A(2, 2);
    T q = trace / T{3};
    T p2 = (A(0, 0) - q) * (A(0, 0) - q) + (A(1, 1) - q) * (A(1, 1) - q) +
           (A(2, 2) - q) * (A(2, 2) - q) + T{2} * p1;
    T p = sqrt(p2 / T{6});

    // p is 0 exactly when A is isotropic (a scalar multiple of Identity,
    // i.e. all three eigenvalues already equal q) -- the trig formula
    // below divides by p and is 0/0-indeterminate there, producing NaN
    // instead of the q it should. Substitute a safe nonzero divisor for
    // just the division (its result is discarded below wherever the mask
    // says isotropic) rather than branching, so this stays correct
    // per-lane for a batched T the same way the rest of this function is.
    auto isotropic = p2 <= T{1e-10};
    T safe_p = util::Select(isotropic, T{1}, p);
    Matrix3x3 B = (T{1} / safe_p) * (A - q * Matrix3x3::Identity());
    T r = min(max(B.Determinant() / T{2}, T{-1}), T{1});
    T phi = acos(r) / T{3};

    T eig3_raw = q + T{2} * p * cos(phi);
    T eig1_raw = q + T{2} * p * cos(phi + T{2 * M_PI / 3});
    T eig3 = util::Select(isotropic, q, eig3_raw);
    T eig1 = util::Select(isotropic, q, eig1_raw);
    T eig2 = trace - eig1 - eig3;

    // A per-lane batch has no single sort order, so this can't use
    // std::sort -- instead it's a branchless 3-element sorting network
    // (min/max only) that sorts each lane independently.
    T lo = min(eig1, eig2);
    T hi = max(eig1, eig2);
    T sorted_hi = max(hi, eig3);
    T mid_candidate = min(hi, eig3);
    T sorted_lo = min(lo, mid_candidate);
    T sorted_mid = max(lo, mid_candidate);

    return {sorted_lo, sorted_mid, sorted_hi};
  }

  // Whether this is a realizable rigid body: positive mass, and a rotational
  // inertia about the center of mass that's positive semidefinite and meets the
  // triangle inequality.
  //
  // epsilon: the tolerance on each check.
  // Returns: a mask, set where it's valid.
  // Example: assert(util::AllTrue(inertia.IsPhysicallyValid()));
  constexpr Mask IsPhysicallyValid(float epsilon = 1e-8) const {
    Mask valid = (mass_ > T{0});
    Matrix3x3 I_com =
        RotationalMatrix() + (T{1} / mass_) * (h_.Skew() * h_.Skew());
    auto eig =
        SymmetricEigenvalues(I_com);  // ascending: eig[0] <= eig[1] <= eig[2]
    valid = valid & (eig[0] >= T{-epsilon});  // PSD
    valid = valid &
            (eig[0] + eig[1] >= eig[2] - T{epsilon});  // triangle inequality
    return valid;
  }

  T mass_;     // m, kg
  Vector3 h_;  // m c, kg m
  // I_o about the origin, kg m^2: xx, xy, xz, yy, yz, zz.
  std::array<T, kNumInertiaElements> inertias_;
};

// A dense 6x6 spatial inertia operator: an articulated body's inertia, or
// (Inverted) its inverse, over T, a scalar or a batch. Inverted is part of the
// type, so only the right Apply overloads exist for each.
// Example: InertiaOperator<float> i_a = body.AsArticulated();
template <util::ArithmeticLike T, bool Inverted>
class InertiaOperator {
  using Mask = decltype(std::declval<T>() == std::declval<T>());

  using Matrix6x6 = math::Matrix6x6<T>;

 public:
  using ScalarType = T;

  // Constructors
  constexpr InertiaOperator() : data_() {}
  constexpr explicit InertiaOperator(const Matrix6x6& data) : data_(data) {}

  // Static Constructors
  static constexpr InertiaOperator Zero() { return {}; }
  constexpr InertiaOperator& SetZero() {
    data_.SetZero();
    return *this;
  }
  static constexpr InertiaOperator Identity() {
    return InertiaOperator(Matrix6x6::Identity());
  }
  constexpr InertiaOperator& SetIdentity() {
    data_.SetIdentity();
    return *this;
  }
  static constexpr InertiaOperator PaddingSeed() { return Zero(); }

  // Access
  constexpr std::tuple<Matrix6x6> ToTuple() const {
    return std::make_tuple(data_);
  }
  constexpr const Matrix6x6& AsMatrix() const { return data_; }
  constexpr bool IsInverse() const { return Inverted; }
  // The same inertia as a rigid body's sparse parameters.
  //
  // Returns: the Inertia.
  // Requires: rigid-body block structure (IsSparseRepresentable).
  // Example: Inertia<float> body = i_a.AsSparse();
  constexpr Inertia<T> AsSparse() const {
    static_assert(!Inverted, "Cannot convert InverseInertia to Inertia");
    assert(
        util::AllTrue(IsSparseRepresentable()) &&
        "InertiaOperator does not have rigid-body-inertia block "
        "structure "
        " and cannot be converted to Inertia"
    );
    return {
        data_(3, 3),
        {data_(2, 4), data_(0, 5), data_(1, 3)},
        data_(0, 0),
        data_(1, 1),
        data_(2, 2),
        data_(0, 1),
        data_(0, 2),
        data_(1, 2)
    };
  }

  // Comparison
  friend constexpr Mask operator==(
      const InertiaOperator& a, const InertiaOperator& b
  ) {
    return a.data_ == b.data_;
  }
  friend constexpr Mask operator!=(
      const InertiaOperator& a, const InertiaOperator& b
  ) {
    return a.data_ != b.data_;
  }
  constexpr Mask IsApprox(const InertiaOperator& other, float epsilon = 1e-5)
      const {
    return data_.IsApprox(other.data_, epsilon);
  }
  // Whether every entry is within `epsilon` of zero.
  //
  // epsilon: the largest magnitude allowed.
  // Returns: a mask, set where every entry is.
  // Example: if (util::AllTrue(i_a.IsZero())) { ... }
  constexpr Mask IsZero(float epsilon = 1e-8) const {
    return data_.IsZero(epsilon);
  }

  // Elementwise Arithmetic
  constexpr InertiaOperator operator+(const InertiaOperator& other) const {
    return InertiaOperator(data_ + other.data_);
  }
  constexpr InertiaOperator operator+(const Inertia<T>& other) const {
    static_assert(!Inverted, "Cannot add Inertia to InverseInertia");
    return other.AsArticulated() += *this;
  }
  constexpr InertiaOperator operator-(const InertiaOperator& other) const {
    return InertiaOperator(data_ - other.data_);
  }
  constexpr InertiaOperator operator-(const Inertia<T>& other) const {
    static_assert(!Inverted, "Cannot subtract Inertia from InverseInertia");
    return InertiaOperator(data_ - other.AsArticulated().AsMatrix());
  }
  constexpr InertiaOperator& operator+=(const InertiaOperator& other) {
    data_ += other.data_;
    return *this;
  }
  constexpr InertiaOperator& operator+=(const Inertia<T>& other) {
    static_assert(!Inverted, "Cannot add Inertia to InverseInertia");
    return *this += other.AsArticulated();
  }
  constexpr InertiaOperator& operator-=(const InertiaOperator& other) {
    data_ -= other.data_;
    return *this;
  }
  constexpr InertiaOperator& operator-=(const Inertia<T>& other) {
    static_assert(!Inverted, "Cannot subtract Inertia from InverseInertia");
    return *this -= other.AsArticulated();
  }

  // Scalar Algebra
  constexpr InertiaOperator operator*(T scalar) const {
    return InertiaOperator(data_ * scalar);
  }
  constexpr InertiaOperator operator/(T scalar) const {
    return InertiaOperator(data_ / scalar);
  }
  constexpr InertiaOperator& operator*=(T scalar) {
    data_ *= scalar;
    return *this;
  }
  constexpr InertiaOperator& operator/=(T scalar) {
    data_ /= scalar;
    return *this;
  }

  // The momentum at velocity `v`. Not for an inverse.
  //
  // v: the velocity.
  // Returns: I v.
  // Example: auto h = i_a.Apply(v);
  constexpr SpatialMomentum<T> Apply(const SpatialVelocity<T>& v) const {
    static_assert(!Inverted, "Cannot apply InverseInertia to SpatialVelocity");
    return (data_ * v).template As<SpatialMomentum>();
  }
  // The force at acceleration `v`. Not for an inverse.
  //
  // v: the acceleration.
  // Returns: I a.
  // Example: auto f = i_a.Apply(a);
  constexpr SpatialForce<T> Apply(const SpatialAcceleration<T>& v) const {
    static_assert(
        !Inverted, "Cannot apply InverseInertia to SpatialAcceleration"
    );
    return (data_ * v).template As<SpatialForce>();
  }

  // The velocity carrying momentum `v`. Only for an inverse.
  //
  // v: the momentum.
  // Returns: I^-1 h.
  // Example: auto v = i_inv.Apply(h);
  constexpr SpatialVelocity<T> Apply(const SpatialMomentum<T>& v) const {
    static_assert(Inverted, "Cannot apply InertiaOperator to SpatialMomentum");
    return (data_ * v).template As<SpatialVelocity>();
  }
  // The acceleration force `v` gives. Only for an inverse.
  //
  // v: the force.
  // Returns: I^-1 f.
  // Example: auto a = i_inv.Apply(f);
  constexpr SpatialAcceleration<T> Apply(const SpatialForce<T>& v) const {
    static_assert(
        Inverted, "Cannot apply InertiaOperator to SpatialAcceleration"
    );
    return (data_ * v).template As<SpatialAcceleration>();
  }

  // Matrix Operations
  constexpr InertiaOperator operator*(const InertiaOperator& other) const {
    return InertiaOperator(data_ * other.data_);
  }
  constexpr InertiaOperator operator*(const Matrix6x6& m) const {
    return InertiaOperator(data_ * m);
  }
  friend constexpr InertiaOperator operator*(
      const Matrix6x6& m, const InertiaOperator& d
  ) {
    return InertiaOperator(m * d.data_);
  }
  constexpr InertiaOperator Transpose() const {
    return InertiaOperator(data_.Transpose());
  }
  constexpr InertiaOperator& TransposeInPlace() {
    data_.TransposeInPlace();
    return *this;
  }
  // The inverse operator.
  //
  // Returns: I^-1, or I for an inverse.
  // Requires: an invertible operator.
  // Example: auto i_inv = i_a.Inverse();
  constexpr InertiaOperator<T, !Inverted> Inverse() const {
    return InertiaOperator<T, !Inverted>(data_.Inverse());
  }
  // The inverse of the block of rows and columns `m` keeps, the rest zero
  // (Matrix::MaskedInverse).
  //
  // MaskT: a MaskLike with 6 bits.
  // m: which rows and columns are active.
  // Returns: the masked inverse.
  // Requires: the active block is invertible.
  // Example: auto d_inv = d.MaskedInverse(active);
  template <math::MaskLike MaskT>
    requires(MaskT::Size() == 6)
  constexpr InertiaOperator<T, !Inverted> MaskedInverse(const MaskT& m) const {
    return InertiaOperator<T, !Inverted>(data_.MaskedInverse(m));
  }

 private:
  // Whether this has a rigid body's block structure, so AsSparse can hold it:
  // m times identity bottom right, a symmetric top left, a skew top right, and
  // its transpose bottom left.
  //
  // epsilon: the tolerance on each check.
  // Returns: a mask, set where it does.
  // Example: if (util::AllTrue(i_a.IsSparseRepresentable())) { ... }
  constexpr Mask IsSparseRepresentable(float epsilon = 1e-6) const {
    using std::abs;
    using xsimd::abs;

    // Bottom-right block must be m*Identity for some scalar m.
    T m = data_(3, 3);
    Mask valid = (m > T{0});
    valid = valid & (abs(data_(4, 4) - m) <= epsilon);
    valid = valid & (abs(data_(5, 5) - m) <= epsilon);
    valid = valid & (abs(data_(3, 4)) <= epsilon);
    valid = valid & (abs(data_(3, 5)) <= epsilon);
    valid = valid & (abs(data_(4, 5)) <= epsilon);

    // Top-left block (I_o) must be symmetric.
    valid = valid & (abs(data_(0, 1) - data_(1, 0)) <= epsilon);
    valid = valid & (abs(data_(0, 2) - data_(2, 0)) <= epsilon);
    valid = valid & (abs(data_(1, 2) - data_(2, 1)) <= epsilon);

    // Top-right block must be skew-symmetric (diag zero, antisymmetric).
    valid = valid & (abs(data_(0, 3)) <= epsilon);
    valid = valid & (abs(data_(1, 4)) <= epsilon);
    valid = valid & (abs(data_(2, 5)) <= epsilon);
    valid = valid & (abs(data_(0, 4) + data_(1, 3)) <= epsilon);
    valid = valid & (abs(data_(0, 5) + data_(2, 3)) <= epsilon);
    valid = valid & (abs(data_(1, 5) + data_(2, 4)) <= epsilon);

    // Bottom-left block must equal the transpose of the top-right block.
    valid = valid & (abs(data_(3, 0) - data_(0, 3)) <= epsilon);
    valid = valid & (abs(data_(3, 1) - data_(1, 3)) <= epsilon);
    valid = valid & (abs(data_(3, 2) - data_(2, 3)) <= epsilon);
    valid = valid & (abs(data_(4, 0) - data_(0, 4)) <= epsilon);
    valid = valid & (abs(data_(4, 1) - data_(1, 4)) <= epsilon);
    valid = valid & (abs(data_(4, 2) - data_(2, 4)) <= epsilon);
    valid = valid & (abs(data_(5, 0) - data_(0, 5)) <= epsilon);
    valid = valid & (abs(data_(5, 1) - data_(1, 5)) <= epsilon);
    valid = valid & (abs(data_(5, 2) - data_(2, 5)) <= epsilon);

    return valid;
  }

  Matrix6x6 data_;  // the dense operator
};

// An articulated inertia, as a template on the scalar alone: an Assembler's
// target must take one scalar parameter, so this curries Inverted.
template <typename T>
using ArticulatedInertiaOperator = InertiaOperator<T, false>;
// An inverse articulated inertia, curried the same way.
template <typename T>
using InvertedArticulatedInertiaOperator = InertiaOperator<T, true>;

}  // namespace achilles::domain::spatial
