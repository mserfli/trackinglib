#ifndef E4D3E13A_DB2E_427E_BA99_4F251275B082
#define E4D3E13A_DB2E_427E_BA99_4F251275B082

#include "math/linalg/triangular_matrix.h"

#include "math/linalg/matrix.hpp" // IWYU pragma: keep
#include <cmath>
#include <limits>

namespace tracking
{
namespace math
{

// Forward declarations to prevent cyclic includes
template <typename ValueType_, sint32 Size_>
class DiagonalMatrix;

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
class SquareMatrix;

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::TriangularMatrix(const BaseSquareMatrix& other) noexcept
    : BaseSquareMatrix{}
{
  // copy triangular elements from other
  for (sint32 row = 0; row < Size_; ++row)
  {
    this->at_unsafe(row, row) = other.at_unsafe(row, row);
    for (sint32 col = row + 1; col < Size_; ++col)
    {
      const sint32 rowIdx = IsLower_ ? col : row;
      const sint32 colIdx = IsLower_ ? row : col;

      this->at_unsafe(rowIdx, colIdx) = other.at_unsafe(rowIdx, colIdx);
    }
  }
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::FromList(
    const std::initializer_list<std::initializer_list<ValueType_>>& list) noexcept -> tl::expected<TriangularMatrix, Errors>
{
  const auto square = BaseSquareMatrix::FromList(list);
  if (!square)
  {
    return tl::unexpected<Errors>{square.error()};
  }
  return TriangularMatrix{square.value()};
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
template <sint32 SrcSize, sint32 SrcCount, sint32 SrcRowBeg, sint32 SrcColBeg, sint32 DstRowBeg, sint32 DstColBeg>
inline void TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::setBlock(
    const TriangularMatrix<ValueType_, SrcSize, IsLower_, IsRowMajor_>& block)
{
  static_assert(SrcCount > 1, "use scalar access operator for block copy size == 1");
  static_assert(SrcRowBeg + SrcCount <= SrcSize, "copy to many rows from src");
  static_assert(SrcColBeg + SrcCount <= SrcSize, "copy to many cols from src");

  static_assert(DstRowBeg + SrcCount <= Size_, "copy to many rows to dst");
  static_assert(DstColBeg + SrcCount <= Size_, "copy to many cols to dst");

  constexpr bool checkSrcAccess = IsLower_ ? SrcRowBeg >= SrcColBeg : SrcRowBeg <= SrcColBeg;
  static_assert(checkSrcAccess, "accessing off diagonal part of src triangular matrix");
  constexpr bool checkDstAccess = IsLower_ ? DstRowBeg >= DstColBeg : DstRowBeg <= DstColBeg;
  static_assert(checkDstAccess, "accessing off diagonal part of dst triangular matrix");

  for (sint32 row = 0; row < SrcCount; ++row)
  {
    for (sint32 col = 0; col <= row; ++col)
    {
      if (IsLower_) // will be optimized out because isLower can be deduced at compile time
      {
        this->at_unsafe(DstRowBeg + row, DstColBeg + col) = block.at_unsafe(SrcRowBeg + row, SrcColBeg + col);
      }
      else
      {
        this->at_unsafe(DstRowBeg + col, DstColBeg + row) = block.at_unsafe(SrcRowBeg + col, SrcColBeg + row);
      }
    }
  }
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
template <sint32 Cols_, bool IsRowMajor2_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator*(
    const Matrix<ValueType_, Size_, Cols_, IsRowMajor2_>& mat) const -> Matrix<ValueType_, Size_, Cols_, IsRowMajor2_>
{
  Matrix<ValueType_, Size_, Cols_, IsRowMajor2_> result{};
  if (IsLower_)
  {
    for (auto i = 0; i < Size_; ++i)
    {
      for (auto k = 0; k <= i; ++k)
      {
        for (auto j = 0; j < Cols_; ++j)
        {
          result.at_unsafe(i, j) += this->at_unsafe(i, k) * mat.at_unsafe(k, j);
        }
      }
    }
  }
  else
  {
    for (auto i = 0; i < Size_; ++i)
    {
      for (auto k = i; k < Size_; ++k)
      {
        for (auto j = 0; j < Cols_; ++j)
        {
          result.at_unsafe(i, j) += this->at_unsafe(i, k) * mat.at_unsafe(k, j);
        }
      }
    }
  }
  return result;
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator*(const TriangularMatrix& mat) const
    -> TriangularMatrix
{
  TriangularMatrix result{};
  if (IsLower_)
  {
    for (auto i = 0; i < Size_; ++i)
    {
      for (auto k = 0; k <= i; ++k)
      {
        for (auto j = 0; j <= k; ++j)
        {
          result.at_unsafe(i, j) += this->at_unsafe(i, k) * mat.at_unsafe(k, j);
        }
      }
    }
  }
  else
  {
    for (auto i = 0; i < Size_; ++i)
    {
      for (auto k = i; k < Size_; ++k)
      {
        for (auto j = k; j < Size_; ++j)
        {
          result.at_unsafe(i, j) += this->at_unsafe(i, k) * mat.at_unsafe(k, j);
        }
      }
    }
  }
  return result;
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator*(
    const TriangularMatrix<ValueType_, Size_, !IsLower_, IsRowMajor_>& mat) const -> BaseSquareMatrix
{
  BaseSquareMatrix const& other{mat};
  return BaseSquareMatrix{this->operator*(other)};
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator*(
    const DiagonalMatrix<ValueType_, Size_>& diag) const -> TriangularMatrix
{
  // each column is multiplied by the corresponding diagonal column element
  auto result{*this};
  if (IsLower_)
  {
    for (auto col = 0; col < Size_; ++col)
    {
      for (auto row = col; row < Size_; ++row)
      {
        result.at_unsafe(row, col) *= diag.at_unsafe(col);
      }
    }
  }
  else
  {
    for (auto col = 0; col < Size_; ++col)
    {
      for (auto row = 0; row <= col; ++row)
      {
        result.at_unsafe(row, col) *= diag.at_unsafe(col);
      }
    }
  }
  return result;
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator*(const ValueType_ scalar) const
    -> TriangularMatrix
{
  auto result{*this};
  result *= scalar;
  return result;
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline void TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator*=(const ValueType_ scalar)
{
  // TODO(matthias): can be optimized as soon as elements are stored in array instead of a SquareMatrix
  if (IsLower_)
  {
    for (sint32 row = 0; row < Size_; ++row)
    {
      for (sint32 col = 0; col <= row; ++col)
      {
        this->at_unsafe(row, col) *= scalar;
      }
    }
  }
  else
  {
    for (sint32 row = 0; row < Size_; ++row)
    {
      for (sint32 col = row; col < Size_; ++col)
      {
        this->at_unsafe(row, col) *= scalar;
      }
    }
  }
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator()(sint32 row, sint32 col) const
    -> tl::expected<ValueType_, Errors>
{
  if (!((IsLower_ && (row >= col)) || (!IsLower_ && (row <= col))))
  {
    return tl::unexpected<Errors>{Errors::invalid_access_idx};
  }
  return BaseSquareMatrix::operator()(row, col);
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::operator()(sint32 row, sint32 col)
    -> tl::expected<std::reference_wrapper<ValueType_>, Errors>
{
  if (!((IsLower_ && (row >= col)) || (!IsLower_ && (row <= col))))
  {
    return tl::unexpected<Errors>{Errors::invalid_access_idx};
  }
  return BaseSquareMatrix::operator()(row, col);
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::at_unsafe(sint32 row,
                                                                                  sint32 col) const noexcept -> ValueType_
{
  assert((IsLower_ ? row >= col : row <= col) && "accessing off-triangular elements");
  return BaseSquareMatrix::at_unsafe(row, col);
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::at_unsafe(sint32 row, sint32 col) noexcept -> ValueType_&
{
  assert((IsLower_ ? row >= col : row <= col) && "accessing off-triangular elements");
  return BaseSquareMatrix::at_unsafe(row, col);
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::transpose() const -> const transpose_type&
{
  return reinterpret_cast<const transpose_type&>(*this);
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::transpose() -> transpose_type&
{
  return reinterpret_cast<transpose_type&>(*this);
}

namespace detail
{
/// \brief Common triangular substitution with selectable legacy clamp.
/// \tparam Clamp Preserve legacy epsilon clipping.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \tparam Lower Triangular orientation.
/// \tparam RowMajor Factor layout.
/// \tparam Columns Number of right-hand sides.
/// \tparam RhsRowMajor RHS layout.
/// \param[in] factor Triangular coefficients.
/// \param[in] b Right-hand sides.
template <bool Clamp, typename T, sint32 N, bool Lower, bool RowMajor, sint32 Columns, bool RhsRowMajor>
auto triangularSubstitution(const TriangularMatrix<T, N, Lower, RowMajor>& factor,
                            const Matrix<T, N, Columns, RhsRowMajor>&      b) -> Matrix<T, N, Columns, RhsRowMajor>
{
  Matrix<T, N, Columns, RhsRowMajor> x{};
  for (sint32 k = 0; k < Columns; ++k)
  {
    for (sint32 step = 0; step < N; ++step)
    {
      const sint32 row = Lower ? step : N - 1 - step;
      T            sum{};
      for (sint32 prior = 0; prior < step; ++prior)
      {
        const sint32 col = Lower ? prior : N - 1 - prior;
        sum += factor.at_unsafe(row, col) * x.at_unsafe(col, k);
      }
      T pivot = factor.at_unsafe(row, row);
      if constexpr (Clamp)
      {
        constexpr T epsilon = std::numeric_limits<T>::epsilon();
        pivot               = (std::abs(pivot) > epsilon) ? pivot : std::copysign(epsilon, pivot);
      }
      x.at_unsafe(row, k) = (b.at_unsafe(row, k) - sum) / pivot;
    }
  }
  return x;
}
} // namespace detail

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
template <sint32 Cols_, bool IsRowMajor2_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::solve(
    const Matrix<ValueType_, Size_, Cols_, IsRowMajor2_>& b) const -> Matrix<ValueType_, Size_, Cols_, IsRowMajor2_>
{
  return detail::triangularSubstitution<true>(*this, b);
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
template <sint32 Cols_, bool IsRowMajor2_>
auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::solve_checked(
    Matrix<ValueType_, Size_, Cols_, IsRowMajor2_>&       output,
    NumericalReport<ValueType_>&                          report,
    const Matrix<ValueType_, Size_, Cols_, IsRowMajor2_>& b) const -> tl::expected<void, Errors>
{
  for (sint32 i = 0; i < Size_; ++i)
  {
    for (sint32 j = 0; j < Size_; ++j)
    {
      if ((IsLower_ ? j <= i : j >= i) && !std::isfinite(this->at_unsafe(i, j)))
      {
        return report.reject(NumericalStage::solve, Errors::nonfinite_input);
      }
    }
    for (sint32 k = 0; k < Cols_; ++k)
    {
      if (!std::isfinite(b.at_unsafe(i, k)))
      {
        return report.reject(NumericalStage::solve, Errors::nonfinite_input);
      }
    }
    if (this->at_unsafe(i, i) == ValueType_{0})
    {
      return report.reject(NumericalStage::solve, Errors::invalid_solve);
    }
  }
  const auto candidate = detail::triangularSubstitution<false>(*this, b);
  for (sint32 i = 0; i < Size_; ++i)
  {
    for (sint32 k = 0; k < Cols_; ++k)
    {
      if (!std::isfinite(candidate.at_unsafe(i, k)))
      {
        return report.reject(NumericalStage::solve, Errors::nonfinite_arithmetic);
      }
    }
  }
  output           = candidate;
  report.committed = true;
  return {};
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::inverse() const -> TriangularMatrix
{
  return TriangularMatrix{this->solve(BaseSquareMatrix::Identity())};
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::determinant() const -> ValueType_
{
  ValueType_ det{1.0};
  for (auto idx = 0; idx < Size_; ++idx)
  {
    det *= this->at_unsafe(idx, idx);
  }
  return det;
}

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
inline auto TriangularMatrix<ValueType_, Size_, IsLower_, IsRowMajor_>::isUnitUpperTriangular() const noexcept -> bool
{
  auto isValid = true;
  for (auto idx = 0; idx < Size_; ++idx)
  {
    isValid = isValid && (static_cast<ValueType_>(1.0) == this->at_unsafe(idx, idx));
  }
  return isValid;
}


} // namespace math
} // namespace tracking

#endif // E4D3E13A_DB2E_427E_BA99_4F251275B082
