// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Fixed-size matrices and blocks.

#pragma once

#include <array>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <initializer_list>
#include <tuple>
#include <type_traits>
#include <utility>
#include <xsimd/xsimd.hpp>

#include "activation_mask.hpp"
#include "util/simd_ops.hpp"

namespace achilles::domain::math {

// A view of an R x C block of a Matrix, read and written in place (MatrixBlock
// below).
template <
    util::ArithmeticLike T,
    std::size_t R,
    std::size_t C,
    bool IsConst = false,
    bool Transposed = false>
class MatrixBlock;

namespace detail {
// Selects Matrix's constructor that leaves the entries unset, for a result
// whose every entry is about to be written.
// Example: Matrix<T, M, P> result(detail::Uninitialized{});
struct Uninitialized {};
}  // namespace detail

// An M x N matrix of T, a scalar or a batch, stored row-major. Every
// domain vector and spatial type is built on it. Comparisons give masks, so
// they work per lane.
// Example: Matrix<float, 3, 3> r = Matrix<float, 3, 3>::Identity();
template <util::ArithmeticLike T, std::size_t M, std::size_t N>
class Matrix {
  using Mask = decltype(std::declval<T>() == std::declval<T>());

  // Any shape's product writes straight into another shape's entries.
  template <util::ArithmeticLike, std::size_t, std::size_t>
  friend class Matrix;
  // Its product fills a Matrix through Product.
  template <util::ArithmeticLike, std::size_t, std::size_t, bool, bool>
  friend class MatrixBlock;

  // A matrix with its entries unset, only for a result about to be filled.
  //
  // tag: selects this constructor.
  // Example: Matrix<T, M, P> result(detail::Uninitialized{});
  constexpr explicit Matrix(detail::Uninitialized /*tag*/) {}

 public:
  using ScalarType = T;

  Matrix() : data_() {};
  explicit Matrix(const std::array<T, M * N>& data) : data_(data) {}
  // Takes all M * N entries, row-major.
  //
  // Args: M * N types convertible to T.
  // args: the entries, row by row.
  // Example: Matrix<float, 2, 2> m(1, 2, 3, 4);
  template <typename... Args>
  constexpr explicit Matrix(const Args&... args)
      : data_{static_cast<T>(args)...} {
    static_assert(
        sizeof...(Args) == M * N, "Wrong number of elements for matrix size"
    );
    static_assert(
        (std::is_convertible_v<Args, T> && ...),
        "All arguments must be convertible to T"
    );
  }

  static constexpr Matrix Zero() { return {}; }
  constexpr Matrix& SetZero() {
    data_ = {};
    return *this;
  }
  static constexpr Matrix Ones() {
    Matrix result(detail::Uninitialized{});
    result.data_.fill(T{1});
    return result;
  }
  constexpr Matrix& SetOnes() {
    data_.fill(T{1});
    return *this;
  }
  static constexpr Matrix Identity() {
    static_assert(M == N, "Identity only defined for square matrices");
    Matrix result;
    for (std::size_t i = 0; i < M; ++i) {
      result(i, i) = T{1};
    }
    return result;
  }
  constexpr Matrix& SetIdentity() {
    static_assert(M == N, "SetIdentity is only defined for square matrices");
    SetZero();
    for (std::size_t i = 0; i < M; ++i) {
      (*this)(i, i) = T{1};
    }
    return *this;
  }
  static constexpr Matrix PaddingSeed() { return Zero(); }

  // Access
  constexpr auto ToTuple() const {
    return ToTupleImpl(std::make_index_sequence<M * N>{});
  }
  constexpr std::size_t Rows() const { return M; }
  constexpr std::size_t Cols() const { return N; }
  constexpr T& operator()(std::size_t i, std::size_t j) {
    assert(i < M && j < N && "Matrix indices out of bounds");
    return data_[i * N + j];
  }
  constexpr const T& operator()(std::size_t i, std::size_t j) const {
    assert(i < M && j < N && "Matrix indices out of bounds");
    return data_[i * N + j];
  }
  constexpr T& operator[](std::size_t i) {
    assert(i < M * N && "Matrix index out of bounds");
    return data_[i];
  }
  constexpr const T& operator[](std::size_t i) const {
    assert(i < M * N && "Matrix index out of bounds");
    return data_[i];
  }
  // Row i, as a copy.
  //
  // i: the row.
  // Returns: a 1 x N matrix.
  // Example: auto top = m.Row(0);
  constexpr Matrix<T, 1, N> Row(std::size_t i) const {
    assert(i < M && "Row index out of bounds");

    Matrix<T, 1, N> result(detail::Uninitialized{});
    for (std::size_t j = 0; j < N; ++j) {
      result.data_[j] = (*this)(i, j);
    }
    return result;
  }
  // Column j, as a copy.
  //
  // j: the column.
  // Returns: an M x 1 matrix.
  // Example: auto axis = s.Column(0);
  constexpr Matrix<T, M, 1> Column(std::size_t j) const {
    assert(j < N && "Column index out of bounds");

    Matrix<T, M, 1> result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M; ++i) {
      result.data_[i] = (*this)(i, j);
    }
    return result;
  }
  // The R x C block at (row_start, col_start), as a copy.
  //
  // R: the block's rows.
  // C: the block's columns.
  // row_start: its first row.
  // col_start: its first column.
  // Returns: the block.
  // Requires: the block lies inside the matrix.
  // Example: auto rotation = m.Submatrix<3, 3>(0, 0);
  template <std::size_t R, std::size_t C>
  constexpr Matrix<T, R, C> Submatrix(
      std::size_t row_start, std::size_t col_start
  ) const {
    static_assert(
        R <= M && C <= N,
        "Submatrix dimensions must be less than or equal to original "
        "matrix dimensions"
    );
    assert(
        row_start + R <= M && col_start + C <= N &&
        "Submatrix indices out of bounds"
    );
    Matrix<T, R, C> result(detail::Uninitialized{});
    for (std::size_t i = 0; i < R; ++i) {
      for (std::size_t j = 0; j < C; ++j) {
        result(i, j) = (*this)(row_start + i, col_start + j);
      }
    }
    return result;
  }
  // Overwrites the R x C block at (row_start, col_start).
  //
  // R: the block's rows.
  // C: the block's columns.
  // row_start: its first row.
  // col_start: its first column.
  // submatrix: the new block.
  // Requires: the block lies inside the matrix.
  // Example: m.SetSubmatrix(3, 3, Matrix<float, 3, 3>::Zero());
  template <std::size_t R, std::size_t C>
  constexpr void SetSubmatrix(
      std::size_t row_start,
      std::size_t col_start,
      const Matrix<T, R, C>& submatrix
  ) {
    static_assert(
        R <= M && C <= N,
        "Submatrix dimensions must be less than or equal to original "
        "matrix dimensions"
    );
    assert(
        row_start + R <= M && col_start + C <= N &&
        "Submatrix indices out of bounds"
    );
    for (std::size_t i = 0; i < R; ++i) {
      for (std::size_t j = 0; j < C; ++j) {
        (*this)(row_start + i, col_start + j) = submatrix(i, j);
      }
    }
  }
  // A writable view of the R x C block at (row_start, col_start).
  //
  // R: the block's rows.
  // C: the block's columns.
  // row_start: its first row.
  // col_start: its first column.
  // Returns: the view, valid while this matrix lives.
  // Requires: the block lies inside the matrix.
  // Example: m.Block<3, 3>(0, 3) = skew;
  template <std::size_t R, std::size_t C>
  constexpr MatrixBlock<T, R, C> Block(
      std::size_t row_start, std::size_t col_start
  ) {
    assert(row_start + R <= M && col_start + C <= N);
    return MatrixBlock<T, R, C>(data_.data(), N, row_start, col_start);
  }

  // A read-only view of the R x C block at (row_start, col_start).
  //
  // R: the block's rows.
  // C: the block's columns.
  // row_start: its first row.
  // col_start: its first column.
  // Returns: the view, valid while this matrix lives.
  // Requires: the block lies inside the matrix.
  // Example: auto top_left = m.Block<3, 3>(0, 0);
  template <std::size_t R, std::size_t C>
  constexpr MatrixBlock<T, R, C, true> Block(
      std::size_t row_start, std::size_t col_start
  ) const {
    assert(row_start + R <= M && col_start + C <= N);
    return MatrixBlock<T, R, C, true>(data_.data(), N, row_start, col_start);
  }

  // Comparison
  friend constexpr Mask operator==(const Matrix& a, const Matrix& b) {
    Mask result = (a.data_[0] == b.data_[0]);
    for (std::size_t i = 1; i < M * N; ++i) {
      result = result & (a.data_[i] == b.data_[i]);
    }
    return result;
  }
  friend constexpr Mask operator!=(const Matrix& a, const Matrix& b) {
    return !(a == b);
  }
  // Whether every entry is within `epsilon` of `other`'s.
  //
  // other: the matrix to compare with.
  // epsilon: the largest difference allowed.
  // Returns: a mask, set where every entry is within epsilon.
  // Example: EXPECT_TRUE(util::AllTrue(m.IsApprox(expected)));
  constexpr Mask IsApprox(const Matrix& other, float epsilon = 1e-5F) const {
    using std::abs;
    using xsimd::abs;

    Mask result = abs(data_[0] - other[0]) <= epsilon;
    for (std::size_t i = 1; i < M * N; ++i) {
      result = result & (abs(data_[i] - other[i]) <= epsilon);
    }
    return result;
  }
  // Whether every entry is within `epsilon` of zero.
  //
  // epsilon: the largest magnitude allowed.
  // Returns: a mask, set where every entry is.
  // Example: if (util::AllTrue(m.IsZero())) { ... }
  constexpr Mask IsZero(float epsilon = 1e-8F) const {
    return this->IsApprox(Matrix::Zero(), epsilon);
  }

  // Every entry converted to U.
  //
  // U: the new element type.
  // Returns: the converted matrix.
  // Example: auto d = m.Cast<double>();
  template <typename U>
  constexpr Matrix<U, M, N> Cast() const {
    Matrix<U, M, N> result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = static_cast<U>(data_[i]);
    }
    return result;
  }

  // Elementwise Arithmetic
  constexpr Matrix operator+(const Matrix& other) const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = data_[i] + other[i];
    }
    return result;
  }
  constexpr Matrix operator-(const Matrix& other) const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = data_[i] - other[i];
    }
    return result;
  }
  constexpr Matrix operator-() const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = -data_[i];
    }
    return result;
  }
  constexpr Matrix& NegateInPlace() {
    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] = -data_[i];
    }
    return *this;
  }
  constexpr Matrix Abs() const {
    using std::abs;
    using xsimd::abs;

    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = abs(data_[i]);
    }
    return result;
  }
  constexpr Matrix& AbsInPlace() {
    using std::abs;
    using xsimd::abs;

    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] = abs(data_[i]);
    }
    return *this;
  }
  constexpr Matrix Min(const Matrix& other) const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = xsimd::min(data_[i], other[i]);
    }
    return result;
  }
  constexpr Matrix Max(const Matrix& other) const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = xsimd::max(data_[i], other[i]);
    }
    return result;
  }
  constexpr Matrix Clamp(const Matrix& lo, const Matrix& hi) const {
    return Max(lo).Min(hi);
  }
  // Picks each entry from if_true or if_false, per lane.
  //
  // mask: which lanes take if_true.
  // if_true: the matrix where the mask is set.
  // if_false: the matrix where it isn't.
  // Returns: the per-lane choice.
  // Example: auto m = Matrix<float, 3, 1>::Select(mask, a, b);
  static constexpr Matrix Select(
      const Mask& mask, const Matrix& if_true, const Matrix& if_false
  ) {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = util::Select(mask, if_true[i], if_false[i]);
    }
    return result;
  }
  constexpr Matrix& operator+=(const Matrix& other) {
    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] += other[i];
    }
    return *this;
  }
  constexpr Matrix& operator-=(const Matrix& other) {
    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] -= other[i];
    }
    return *this;
  }

  // Scalar Algebra
  constexpr Matrix operator*(T scalar) const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = data_[i] * scalar;
    }
    return result;
  }
  friend Matrix operator*(T scalar, const Matrix& m) { return m * scalar; }
  constexpr Matrix operator/(T scalar) const {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M * N; ++i) {
      result[i] = data_[i] / scalar;
    }
    return result;
  }
  constexpr Matrix& operator*=(T scalar) {
    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] *= scalar;
    }
    return *this;
  }
  constexpr Matrix& operator/=(T scalar) {
    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] /= scalar;
    }
    return *this;
  }

  // The matrix product (Product).
  //
  // P: the right-hand side's columns.
  // other: the right-hand side.
  // Returns: this * other, M x P.
  // Example: auto v = s * qd;
  template <std::size_t P>
  constexpr Matrix<T, M, P> operator*(const Matrix<T, N, P>& other) const {
    return Matrix<T, M, P>::Product(*this, other);
  }
  // The transpose, as a copy.
  //
  // Returns: an N x M matrix.
  // Example: auto st = s.Transpose();
  constexpr Matrix<T, N, M> Transpose() const {
    Matrix<T, N, M> result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M; ++i) {
      for (std::size_t j = 0; j < N; ++j) {
        result(j, i) = (*this)(i, j);
      }
    }
    return result;
  }
  // Transposes a square matrix in place.
  //
  // Returns: this matrix.
  // Example: m.TransposeInPlace();
  constexpr Matrix& TransposeInPlace() {
    static_assert(
        M == N,
        "TransposeInPlace is only defined for square matrices; use "
        "Transpose() for non-square"
    );
    for (std::size_t i = 0; i < M; ++i) {
      for (std::size_t j = i + 1; j < N; ++j) {
        T tmp = (*this)(i, j);
        (*this)(i, j) = (*this)(j, i);
        (*this)(j, i) = tmp;
      }
    }
    return *this;
  }
  // The sum of every entry squared (the squared Frobenius norm).
  //
  // Returns: the sum.
  // Example: T length_squared = v.NormSquared();
  constexpr T NormSquared() const {
    T sum = data_[0] * data_[0];
    for (std::size_t i = 1; i < M * N; ++i) {
      sum += data_[i] * data_[i];
    }
    return sum;
  }
  // The Frobenius norm: a vector's length.
  //
  // Returns: the norm.
  // Example: T length = v.Norm();
  constexpr T Norm() const {
    using std::sqrt;
    using xsimd::sqrt;
    return sqrt(NormSquared());
  }
  // This scaled to unit norm, as a copy.
  //
  // Returns: this / Norm().
  // Example: auto axis = v.Normalize();
  constexpr Matrix Normalize() const {
    Matrix result = *this;
    return result.NormalizeInPlace();
  }
  // Scales this to unit norm, in place.
  //
  // Returns: this matrix.
  // Example: v.NormalizeInPlace();
  constexpr Matrix& NormalizeInPlace() {
    T norm = Norm();
    assert(!util::AnyTrue(norm < T{1e-9}) && "Cannot normalize a zero vector");
    for (std::size_t i = 0; i < M * N; ++i) {
      data_[i] /= norm;
    }
    return *this;
  }
  // The determinant, for a 2x2, 3x3 or 6x6 matrix. The 6x6 one goes by its
  // blocks' Schur complement, which needs the top-left 3x3 block invertible:
  // true of every spatial-inertia-like operator, the only 6x6 used.
  //
  // Returns: the determinant.
  // Requires: for 6x6, an invertible top-left 3x3 block.
  // Example: T det = m.Determinant();
  constexpr T Determinant() const {
    static_assert(M == N, "Determinant is only defined for square matrices");
    static_assert(
        M == 2 || M == 3 || M == 6,
        "Determinant is only implemented for 2x2, 3x3, and 6x6 matrices"
    );
    if constexpr (M == 2) {
      return (*this)(0, 0) * (*this)(1, 1) - (*this)(0, 1) * (*this)(1, 0);
    } else if constexpr (M == 3) {
      return (*this)(0, 0) * ((*this)(1, 1) * (*this)(2, 2) -
                              (*this)(1, 2) * (*this)(2, 1)) -
             (*this)(0, 1) * ((*this)(1, 0) * (*this)(2, 2) -
                              (*this)(1, 2) * (*this)(2, 0)) +
             (*this)(0, 2) * ((*this)(1, 0) * (*this)(2, 1) -
                              (*this)(1, 1) * (*this)(2, 0));
    } else if constexpr (M == 6) {
      // Use block matrix determinant formula for 6x6 matrices. This Schur-
      // complement approach requires the top-left 3x3 block to be
      // invertible, which does not hold for an arbitrary 6x6 matrix -- it
      // is only valid here because Matrix<T, 6, 6> is used exclusively for
      // spatial-inertia-like operators, whose top-left (rotational
      // inertia) block is guaranteed invertible whenever the matrix itself
      // is a physically valid, symmetric positive definite inertia
      // operator (every principal submatrix of an SPD matrix is
      // invertible).
      Matrix<T, 3, 3> A = Submatrix<3, 3>(0, 0);
      Matrix<T, 3, 3> B = Submatrix<3, 3>(0, 3);
      Matrix<T, 3, 3> C = Submatrix<3, 3>(3, 0);
      Matrix<T, 3, 3> D = Submatrix<3, 3>(3, 3);

      T detA = A.Determinant();
      assert(
          util::AllTrue(IsNonSingularDeterminant(detA)) &&
          "Determinant (6x6): top-left 3x3 block must be invertible -- "
          "only defined for spatial-inertia-like matrices"
      );

      Matrix<T, 3, 3> schur = D - C * A.InverseInPlace() * B;
      return detA * schur.Determinant();
    }
  }

  // The sum of the diagonal.
  //
  // Returns: the trace.
  // Example: T tr = m.Trace();
  constexpr T Trace() const {
    static_assert(M == N, "Trace is only defined for square matrices");
    T sum = data_[0];
    for (std::size_t i = 1; i < M; ++i) {
      sum += (*this)(i, i);
    }
    return sum;
  }
  // Inverts a 2x2, 3x3 or 6x6 matrix in place.
  //
  // Returns: this matrix.
  // Requires: an invertible matrix; for 6x6, see Inverse6x6InPlace.
  // Example: m.InverseInPlace();
  constexpr Matrix& InverseInPlace() {
    static_assert(M == N, "InverseInPlace is only defined for square matrices");
    static_assert(
        M == 2 || M == 3 || M == 6,
        "InverseInPlace is only implemented for 2x2, 3x3, and 6x6 "
        "matrices"
    );
    if constexpr (M == 2) {
      return Inverse2x2InPlace();
    } else if constexpr (M == 3) {
      return Inverse3x3InPlace();
    } else if constexpr (M == 6) {
      return Inverse6x6InPlace();
    }
  }
  // The inverse, as a copy (InverseInPlace).
  //
  // Returns: the inverse.
  // Requires: an invertible matrix.
  // Example: auto d_inv = d.Inverse();
  constexpr Matrix Inverse() const {
    Matrix result = *this;
    result.InverseInPlace();
    return result;
  }

  // The outer product of two column vectors.
  //
  // P: the other vector's length.
  // other: the right-hand vector.
  // Returns: this * other^T, M x P.
  // Example: auto uut = u.OuterProduct(u);
  template <std::size_t P>
  constexpr Matrix<T, M, P> OuterProduct(const Matrix<T, P, 1>& other) const {
    static_assert(N == 1, "Outer product is only defined for vectors");
    Matrix<T, M, P> result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M; ++i) {
      for (std::size_t j = 0; j < P; ++j) {
        result(i, j) = data_[i] * other[j];
      }
    }
    return result;
  }

  // The dot product of two vectors.
  //
  // other: the other vector.
  // Returns: the sum of the entries' products.
  // Example: T d = a.Dot(b);
  constexpr T Dot(const Matrix& other) const {
    static_assert(M == 1 || N == 1, "Dot product is only defined for vectors");
    T sum = data_[0] * other[0];
    for (std::size_t i = 1; i < M * N; ++i) {
      sum += data_[i] * other[i];
    }
    return sum;
  }

  // `v` crossed with each column: v^ * this, where v^ is v's skew matrix, for
  // two thirds of the product's multiplies.
  //
  // v: the left-hand vector.
  // Returns: the 3 x N matrix whose column j is v x column j.
  // Example: auto lever = force_map.CrossColumns(offset.AsMatrix());
  constexpr Matrix CrossColumns(const Matrix<T, 3, 1>& v) const {
    static_assert(M == 3, "CrossColumns is only defined for 3-row matrices");
    Matrix result(detail::Uninitialized{});
    for (std::size_t j = 0; j < N; ++j) {
      const T x = (*this)(0, j);
      const T y = (*this)(1, j);
      const T z = (*this)(2, j);
      result(0, j) = v[1] * z - v[2] * y;
      result(1, j) = v[2] * x - v[0] * z;
      result(2, j) = v[0] * y - v[1] * x;
    }
    return result;
  }
  // `v` crossed with each row: this * (v^)^T, where v^ is v's skew matrix, for
  // two thirds of the product's multiplies.
  //
  // v: the left-hand vector.
  // Returns: the M x 3 matrix whose row i is v x row i.
  // Example: auto lever = force_map.CrossRows(offset.AsMatrix());
  constexpr Matrix CrossRows(const Matrix<T, 3, 1>& v) const {
    static_assert(N == 3, "CrossRows is only defined for 3-column matrices");
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M; ++i) {
      const T x = (*this)(i, 0);
      const T y = (*this)(i, 1);
      const T z = (*this)(i, 2);
      result(i, 0) = v[1] * z - v[2] * y;
      result(i, 1) = v[2] * x - v[0] * z;
      result(i, 2) = v[0] * y - v[1] * x;
    }
    return result;
  }

  // Inverts a 2x2 matrix in place, by its adjugate.
  //
  // Returns: this matrix.
  // Example: m.Inverse2x2InPlace();
  constexpr Matrix& Inverse2x2InPlace() {
    static_assert(
        M == 2 && N == 2, "Inverse2x2InPlace is only defined for 2x2 matrices"
    );

    T a = (*this)(0, 0);
    T b = (*this)(0, 1);
    T c = (*this)(1, 0);
    T d = (*this)(1, 1);

    T inv_det = T{1} / (a * d - b * c);

    (*this)(0, 0) = d * inv_det;
    (*this)(0, 1) = -b * inv_det;
    (*this)(1, 0) = -c * inv_det;
    (*this)(1, 1) = a * inv_det;

    return *this;
  }
  // Inverts a 3x3 matrix in place, by its adjugate.
  //
  // Returns: this matrix.
  // Example: m.Inverse3x3InPlace();
  constexpr Matrix& Inverse3x3InPlace() {
    static_assert(
        M == 3 && N == 3, "Inverse3x3InPlace is only defined for 3x3 matrices"
    );

    T a = (*this)(0, 0);
    T b = (*this)(0, 1);
    T c = (*this)(0, 2);
    T d = (*this)(1, 0);
    T e = (*this)(1, 1);
    T f = (*this)(1, 2);
    T g = (*this)(2, 0);
    T h = (*this)(2, 1);
    T i = (*this)(2, 2);

    T c00 = e * i - f * h;
    T c01 = c * h - b * i;
    T c02 = b * f - c * e;
    T c10 = f * g - d * i;
    T c11 = a * i - c * g;
    T c12 = c * d - a * f;
    T c20 = d * h - e * g;
    T c21 = b * g - a * h;
    T c22 = a * e - b * d;

    T inv_det = T{1} / (a * c00 + b * c10 + c * c20);

    (*this)(0, 0) = c00 * inv_det;
    (*this)(0, 1) = c01 * inv_det;
    (*this)(0, 2) = c02 * inv_det;
    (*this)(1, 0) = c10 * inv_det;
    (*this)(1, 1) = c11 * inv_det;
    (*this)(1, 2) = c12 * inv_det;
    (*this)(2, 0) = c20 * inv_det;
    (*this)(2, 1) = c21 * inv_det;
    (*this)(2, 2) = c22 * inv_det;

    return *this;
  }
  // Inverts a 6x6 matrix in place, blockwise through the Schur complement of
  // its top-left 3x3 block P. Valid for every spatial-inertia-like SPD
  // operator, the only 6x6 matrix used.
  //
  // Returns: this matrix.
  // Requires: P and its Schur complement invertible.
  // Example: m.Inverse6x6InPlace();
  constexpr Matrix& Inverse6x6InPlace() {
    static_assert(
        M == 6 && N == 6, "Inverse6x6InPlace is only defined for 6x6 matrices"
    );

    // Like Determinant()'s M == 6 branch, this Schur-complement inversion
    // requires the top-left 3x3 block (P) and the Schur complement itself
    // to be invertible -- true whenever this matrix is a physically valid
    // spatial-inertia-like SPD operator (the only thing Matrix<T, 6, 6> is
    // used for in this codebase), but not guaranteed for an arbitrary 6x6
    // matrix.
    Matrix<T, 3, 3> p = Submatrix<3, 3>(0, 0);
    Matrix<T, 3, 3> q = Submatrix<3, 3>(0, 3);
    Matrix<T, 3, 3> r = Submatrix<3, 3>(3, 0);
    Matrix<T, 3, 3> s = Submatrix<3, 3>(3, 3);

    assert(
        util::AllTrue(IsNonSingularDeterminant(p.Determinant())) &&
        "Inverse6x6InPlace: top-left 3x3 block (P) must be invertible -- "
        "only defined for spatial-inertia-like matrices"
    );

    // Each product the blocks share is worked out once: six 3x3 products.
    Matrix<T, 3, 3> p_inv = p.Inverse();
    Matrix<T, 3, 3> p_inv_q = p_inv * q;
    Matrix<T, 3, 3> r_p_inv = r * p_inv;
    Matrix<T, 3, 3> sigma = s - r_p_inv * q;

    assert(
        util::AllTrue(IsNonSingularDeterminant(sigma.Determinant())) &&
        "Inverse6x6InPlace: Schur complement (S - R*P^-1*Q) must be "
        "invertible"
    );

    Matrix<T, 3, 3> sigma_inv = sigma.Inverse();
    // P^-1 Q sigma^-1, the top-right block negated.
    Matrix<T, 3, 3> p_inv_q_sigma_inv = p_inv_q * sigma_inv;

    SetSubmatrix(0, 0, p_inv + p_inv_q_sigma_inv * r_p_inv);
    SetSubmatrix(0, 3, -p_inv_q_sigma_inv);
    SetSubmatrix(3, 0, -(sigma_inv * r_p_inv));
    SetSubmatrix(3, 3, sigma_inv);

    return *this;
  }

  // Zeroes every row whose bit in `m` is clear, per lane, in place.
  //
  // MaskT: a MaskLike with M bits.
  // m: which rows to keep.
  // Returns: this matrix.
  // Example: s.ApplyMaskRowsInPlace(active);
  template <MaskLike MaskT>
    requires(MaskT::Size() == M)
  constexpr Matrix& ApplyMaskRowsInPlace(const MaskT& m) {
    for (std::size_t i = 0; i < M; ++i) {
      for (std::size_t j = 0; j < N; ++j) {
        (*this)(i, j) = util::Select(m[i], (*this)(i, j), T{0});
      }
    }
    return *this;
  }
  // Every row whose bit in `m` is clear zeroed, as a copy.
  //
  // MaskT: a MaskLike with M bits.
  // m: which rows to keep.
  // Returns: the masked matrix.
  // Example: auto masked = s.ApplyMaskRows(active);
  template <MaskLike MaskT>
    requires(MaskT::Size() == M)
  constexpr Matrix ApplyMaskRows(const MaskT& m) const {
    Matrix result = *this;
    return result.ApplyMaskRowsInPlace(m);
  }
  // Zeroes every column whose bit in `m` is clear, per lane, in place.
  //
  // MaskT: a MaskLike with N bits.
  // m: which columns to keep.
  // Returns: this matrix.
  // Example: s.ApplyMaskColsInPlace(active);
  template <MaskLike MaskT>
    requires(MaskT::Size() == N)
  constexpr Matrix& ApplyMaskColsInPlace(const MaskT& m) {
    for (std::size_t j = 0; j < N; ++j) {
      for (std::size_t i = 0; i < M; ++i) {
        (*this)(i, j) = util::Select(m[j], (*this)(i, j), T{0});
      }
    }
    return *this;
  }
  // Every column whose bit in `m` is clear zeroed, as a copy.
  //
  // MaskT: a MaskLike with N bits.
  // m: which columns to keep.
  // Returns: the masked matrix.
  // Example: auto masked = s.ApplyMaskCols(active);
  template <MaskLike MaskT>
    requires(MaskT::Size() == N)
  constexpr Matrix ApplyMaskCols(const MaskT& m) const {
    Matrix result = *this;
    return result.ApplyMaskColsInPlace(m);
  }

  // Inverts the block of rows and columns `m` keeps, in place, leaving the rest
  // zero: each dropped row and column becomes identity before inverting, so the
  // matrix stays invertible, and zero after.
  //
  // MaskT: a MaskLike with M bits.
  // m: which rows and columns are active.
  // Returns: this matrix.
  // Requires: the active block is invertible.
  // Example: d.MaskedInverseInPlace(active);
  template <MaskLike MaskT>
    requires(MaskT::Size() == M && M == N)
  constexpr Matrix& MaskedInverseInPlace(const MaskT& m) {
    // Substitute the identity on the diagonal for inactive rows/columns
    // rather than zeroing them outright, which would leave the matrix
    // singular and unable to be inverted.
    for (std::size_t i = 0; i < M; ++i) {
      for (std::size_t j = 0; j < M; ++j) {
        if (j == i) {
          continue;
        }
        (*this)(i, j) = util::Select(m[i], (*this)(i, j), T{0});
        (*this)(j, i) = util::Select(m[i], (*this)(j, i), T{0});
      }
      (*this)(i, i) = util::Select(m[i], (*this)(i, i), T{1});
    }
    return InverseInPlace();
  }
  // The inverse of the block `m` keeps, as a copy (MaskedInverseInPlace).
  //
  // MaskT: a MaskLike with M bits.
  // m: which rows and columns are active.
  // Returns: the masked inverse.
  // Requires: the active block is invertible.
  // Example: auto d_inv = d.MaskedInverse(active);
  template <MaskLike MaskT>
    requires(MaskT::Size() == M && M == N)
  constexpr Matrix MaskedInverse(const MaskT& m) const {
    Matrix result = *this;
    return result.MaskedInverseInPlace(m);
  }

  // Printing
  friend std::ostream& operator<<(
      std::ostream& os, const math::Matrix<T, M, N>& m
  ) {
    os << "Matrix" << M << "x" << N << "(";
    for (std::size_t i = 0; i < M; ++i) {
      os << "(";
      for (std::size_t j = 0; j < N; ++j) {
        os << m(i, j);
        if (j < N - 1) {
          os << ", ";
        }
      }
      os << ")";
      if (i < M - 1) {
        os << ", ";
      }
    }
    os << ")";
    return os;
  }

 private:
  // The product lhs * rhs. Row i is the sum over k of lhs(i, k) times row k
  // of rhs, in N separate accumulators: each multiply-add depends only on its
  // own column's previous one, so they overlap instead of waiting on one
  // running sum.
  //
  // K: the columns of lhs, and the rows of rhs.
  // Lhs: a Matrix or MatrixBlock.
  // lhs: the left-hand side, M x K.
  // rhs: the right-hand side.
  // Returns: lhs * rhs.
  // Example: return Matrix<T, M, P>::Product(*this, other);
  template <std::size_t K, typename Lhs>
    requires std::regular_invocable<const Lhs&, std::size_t, std::size_t>
  static constexpr Matrix Product(const Lhs& lhs, const Matrix<T, K, N>& rhs) {
    Matrix result(detail::Uninitialized{});
    for (std::size_t i = 0; i < M; ++i) {
      std::array<T, N> row{};
      const T first = lhs(i, 0);
      for (std::size_t j = 0; j < N; ++j) {
        row[j] = first * rhs(0, j);
      }
      for (std::size_t k = 1; k < K; ++k) {
        const T a = lhs(i, k);
        for (std::size_t j = 0; j < N; ++j) {
          row[j] = row[j] + (a * rhs(k, j));
        }
      }
      for (std::size_t j = 0; j < N; ++j) {
        result(i, j) = row[j];
      }
    }
    return result;
  }

  // Every entry as a tuple, row-major (ToTuple).
  //
  // Is: 0 .. M * N - 1.
  // Returns: the tuple.
  // Example: auto t = ToTupleImpl(std::make_index_sequence<M * N>{});
  template <std::size_t... Is>
  constexpr auto ToTupleImpl(std::index_sequence<Is...>) const {
    return std::make_tuple(data_[Is]...);
  }

  // Whether a 3x3 block's determinant is far enough from zero to pivot on: the
  // 6x6 Determinant and Inverse6x6InPlace's precondition.
  //
  // det: the block's determinant.
  // Returns: a mask, set where |det| is above a small threshold.
  // Example: assert(util::AllTrue(IsNonSingularDeterminant(p.Determinant())));
  static constexpr Mask IsNonSingularDeterminant(T det) {
    using std::abs;
    using xsimd::abs;
    return abs(det) >= T{1e-9};
  }

  std::array<T, M * N> data_;  // every entry, row-major
};

// An R x C block of a Matrix, read and written in place: a pointer, the
// matrix's row stride and the block's corner. Transposed swaps how it indexes,
// so a transpose is free. Valid while its matrix lives.
// Example: m.Block<3, 3>(0, 3) = r * skew;
template <
    util::ArithmeticLike T,
    std::size_t R,
    std::size_t C,
    bool IsConst,
    bool Transposed>
class MatrixBlock {
  using DataPtr = std::conditional_t<IsConst, const T*, T*>;
  using ElemRef = std::conditional_t<IsConst, const T&, T&>;

 public:
  // A view of the block at (row_start, col_start) of row-major storage.
  //
  // data: the matrix's first entry.
  // stride: the matrix's columns.
  // row_start: the block's first row.
  // col_start: the block's first column.
  // Example: MatrixBlock<float, 3, 3> b(m.data(), 6, 0, 3);
  constexpr MatrixBlock(
      DataPtr data,
      std::size_t stride,
      std::size_t row_start,
      std::size_t col_start
  )
      : data_(data),
        stride_(stride),
        row_start_(row_start),
        col_start_(col_start) {}

  // The block's entry (i, j), in place.
  //
  // i: the row, within the block.
  // j: the column, within the block.
  // Returns: a reference into the matrix.
  // Example: float x = block(1, 2);
  constexpr ElemRef operator()(std::size_t i, std::size_t j) const {
    if constexpr (Transposed) {
      return data_[(row_start_ + j) * stride_ + (col_start_ + i)];
    } else {
      return data_[(row_start_ + i) * stride_ + (col_start_ + j)];
    }
  }

  // The same block, transposed, without copying.
  //
  // Returns: a C x R view of the same entries.
  // Example: auto bt = block.Transpose();
  constexpr MatrixBlock<T, C, R, IsConst, !Transposed> Transpose() const {
    return MatrixBlock<T, C, R, IsConst, !Transposed>(
        data_, stride_, row_start_, col_start_
    );
  }

  // The block times a matrix (Matrix::Product).
  //
  // P: the right-hand side's columns.
  // other: the right-hand side.
  // Returns: block * other, R x P.
  // Example: auto v = m.Block<3, 3>(0, 0) * w;
  template <std::size_t P>
  constexpr Matrix<T, R, P> operator*(const Matrix<T, C, P>& other) const {
    return Matrix<T, R, P>::Product(*this, other);
  }

  // Overwrites the block's entries with `rhs`'s.
  //
  // rhs: the new entries.
  // Returns: this view.
  // Example: m.Block<3, 3>(0, 0) = Matrix<float, 3, 3>::Identity();
  constexpr MatrixBlock& operator=(const Matrix<T, R, C>& rhs) {
    for (std::size_t i = 0; i < R; ++i) {
      for (std::size_t j = 0; j < C; ++j) {
        (*this)(i, j) = rhs(i, j);
      }
    }
    return *this;
  }

 private:
  DataPtr data_;           // the matrix's first entry
  std::size_t stride_;     // the matrix's columns
  std::size_t row_start_;  // the block's first row
  std::size_t col_start_;  // the block's first column
};
// Matrix at shape M x N, as a template on the scalar alone: an Assembler's
// target must take one scalar parameter, so this curries M and N, as
// ActivationMaskFor does for a mask's width.
// Example: using Assembler = Assembler<MatrixFor<6, 6>::Target, T>;
template <std::size_t M, std::size_t N>
struct MatrixFor {
  template <typename T>
  using Target = Matrix<T, M, N>;
};

// A 6x6 matrix: a joint's motion subspace, or an articulated inertia.
template <typename T>
using Matrix6x6 = Matrix<T, 6, 6>;

// A 3x3 matrix: a rotation, or a rotational inertia.
template <typename T>
using Matrix3x3 = Matrix<T, 3, 3>;

// A 2x2 matrix.
template <typename T>
using Matrix2x2 = Matrix<T, 2, 2>;

}  // namespace achilles::domain::math