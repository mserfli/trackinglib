#ifndef D68AD8A7_E600_4155_9580_2BA4AE63E9D4
#define D68AD8A7_E600_4155_9580_2BA4AE63E9D4

#include "math/linalg/covariance_matrix_factored.h"

#include "math/linalg/covariance_matrix_full.hpp" // IWYU pragma: keep
#include "math/linalg/diagonal_matrix.hpp"        // IWYU pragma: keep
#include "math/linalg/matrix.hpp"                 // IWYU pragma: keep
#include "math/linalg/matrix_column_view.hpp"     // IWYU pragma: keep
#include "math/linalg/matrix_row_view.hpp"        // IWYU pragma: keep
#include "math/linalg/modified_gram_schmidt.hpp"  // IWYU pragma: keep
#include "math/linalg/rank1_update.hpp"           // IWYU pragma: keep
#include "math/linalg/square_matrix.hpp"          // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp"      // IWYU pragma: keep
#include <cmath>

namespace tracking
{
namespace math
{

template <typename ValueType_, sint32 Size_>
CovarianceMatrixFactored<ValueType_, Size_>::CovarianceMatrixFactored(const TriangularMatrix<ValueType_, Size_, false, true>& u,
                                                                      const DiagonalMatrix<ValueType_, Size_>& d) noexcept
    : _u{u}
    , _d{d}
{
  assert(_u.isUnitUpperTriangular() && "Bad triangular matrix not fullfilling the constraint IsUnitUpperTriangular");
  assert(_d.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::Identity() -> CovarianceMatrixFactored
{
  CovarianceMatrixFactored cov{TriangularMatrix<ValueType_, Size_, false, true>::Identity(),
                               DiagonalMatrix<ValueType_, Size_>::Identity()};
  return cov;
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::FromDiagonal(const DiagonalMatrix<ValueType_, Size_>& diag)
    -> CovarianceMatrixFactored
{
  assert(diag.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
  return CovarianceMatrixFactored{TriangularMatrix<ValueType_, Size_, false, true>::Identity(), diag};
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::FromList(const std::initializer_list<std::initializer_list<ValueType_>>& u,
                                                           const std::initializer_list<ValueType_>& d) noexcept
    -> tl::expected<CovarianceMatrixFactored, Errors>
{
  const auto upper = TriangularMatrix<ValueType_, Size_, false, true>::FromList(u);
  if (!upper)
  {
    return tl::unexpected<Errors>{upper.error()};
  }
  const auto diagonal = DiagonalMatrix<ValueType_, Size_>::FromList(d);
  if (!diagonal)
  {
    return tl::unexpected<Errors>{diagonal.error()};
  }
  if (!upper.value().isUnitUpperTriangular())
  {
    return tl::unexpected<Errors>{Errors::matrix_not_unit_upper_triangular};
  }
  if (!diagonal.value().isPositiveDefinite())
  {
    return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
  }
  return CovarianceMatrixFactored{upper.value(), diagonal.value()};
}


template <typename ValueType_, sint32 Size_>
void CovarianceMatrixFactored<ValueType_, Size_>::setIdentity()
{
  _u.setIdentity();
  _d.setIdentity();
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFactored<ValueType_, Size_>::operator()(sint32 row,
                                                                    sint32 col) const -> tl::expected<value_type, Errors>
{
  if (!(row >= 0 && row < dim))
  {
    return tl::unexpected<Errors>{Errors::invalid_access_row};
  }
  if (!(col >= 0 && col < dim))
  {
    return tl::unexpected<Errors>{Errors::invalid_access_col};
  }

  return at_unsafe(row, col);
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFactored<ValueType_, Size_>::at_unsafe(sint32 row, sint32 col) const -> ValueType_
{
  // cov(row,col) == cov(col,row), so we swap row and col if row > col
  if (row > col)
  {
    std::swap(row, col);
  }

  ValueType_ result{};
  // calc row, col element of _u * _d * _u.transpose()
  // calc relevant elements of u*d to be rhs multiplied with uT(col::, col)==u(col, col::)
  Vector<ValueType_, Size_> ud{};
  for (auto i = col; i < Size_; ++i)
  {
    ud.at_unsafe(i) = _u.at_unsafe(row, i) * _d.at_unsafe(i);
  }
  MatrixColumnView<ValueType_, Size_, 1, true> const  udView{ud, 0, col, Size_ - 1};
  MatrixRowView<ValueType_, Size_, Size_, true> const uTView{_u, col, col, Size_ - 1};
  result = uTView * udView; // calc the scalar product of ud*uT on relevant elements
  return result;
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFactored<ValueType_, Size_>::operator()() const -> compose_type
{
  math::SquareMatrix cov{_u * _d * _u.transpose()};
  cov.symmetrize();
  return compose_type{std::move(cov)};
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFactored<ValueType_, Size_>::trace() const -> ValueType_
{
  auto res = static_cast<ValueType_>(0);
  for (sint32 i = 0; i < Size_; ++i)
  {
    res += at_unsafe(i, i);
  }
  return res;
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::root(bool allowSemidefinite) const
    -> tl::expected<TriangularMatrix<ValueType_, Size_, false, true>, Errors>
{
  TriangularMatrix<ValueType_, Size_, false, true> root{};
  for (sint32 j = 0; j < Size_; ++j)
  {
    const ValueType_ pivot = _d.at_unsafe(j);
    if (!std::isfinite(pivot) || pivot < ValueType_{0} || (!allowSemidefinite && pivot == ValueType_{0}))
    {
      return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
    }
    for (sint32 i = 0; i <= j; ++i)
    {
      const auto element = _u.at_unsafe(i, j) * std::sqrt(pivot);
      if (!std::isfinite(element))
      {
        return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
      }
      root.at_unsafe(i, j) = element;
    }
  }
  return root;
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::hasFiniteUpperFactor() const noexcept -> bool
{
  for (sint32 j = 0; j < Size_; ++j)
  {
    for (sint32 i = 0; i <= j; ++i)
    {
      if (!std::isfinite(_u.at_unsafe(i, j)))
      {
        return false;
      }
    }
  }
  return true;
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::isPositiveDefinite() const noexcept -> bool
{
  return _d.isPositiveDefinite() && hasFiniteUpperFactor();
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFactored<ValueType_, Size_>::isPositiveSemiDefinite() const -> bool
{
  return _d.isPositiveSemiDefinite() && hasFiniteUpperFactor();
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFactored<ValueType_, Size_>::inverse() const -> tl::expected<CovarianceMatrixFactored, Errors>
{
  if (!isPositiveDefinite())
  {
    return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
  }
  
  const auto inverseWeights = _d.inverse();
  if (!inverseWeights.isPositiveDefinite())
  {
    return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
  }

  // Factor U^-T D^-1 U^-1 directly from the columns of U^-T.
  // The factorization needs row-major U^-T. inverse() on U gives U^-1, and
  // inverse() on U.transpose() preserves its column-major layout. Solving with
  // a row-major identity produces U^-T in the required layout without a copy.
  const Matrix<ValueType_, Size_, Size_, true> columns{_u.transpose().solve(SquareMatrix<ValueType_, Size_, true>::Identity())};
  CovarianceMatrixFactored                     result{};
  if (!ModifiedGramSchmidt<ValueType_, Size_>::run(
          result._u, result._d, SquareMatrix<ValueType_, Size_, true>{}, columns, inverseWeights, ValueType_{0}))
  {
    return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
  }
  return result;
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFactored<ValueType_, Size_>::composed_inverse() const -> tl::expected<compose_type, Errors>
{
  auto               inv_u = _u.inverse();
  auto               inv_d = _d.inverse();
  math::SquareMatrix cov{inv_u.transpose() * inv_d * inv_u};
  cov.symmetrize();
  return compose_type{std::move(cov)};
}

template <typename ValueType_, sint32 Size_>
template <bool IsRowMajor_>
inline void CovarianceMatrixFactored<ValueType_, Size_>::apaT(const SquareMatrix<ValueType_, Size_, IsRowMajor_>& A)
{
  math::ModifiedGramSchmidt<ValueType_, Size_>::run(_u, _d, A);
  assert(_u.isUnitUpperTriangular() && "Bad triangular matrix not fullfilling the constraint IsUnitUpperTriangular");
  assert(_d.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
}

template <typename ValueType_, sint32 Size_>
template <bool IsRowMajor_>
[[nodiscard]] inline auto CovarianceMatrixFactored<ValueType_, Size_>::apaT(
    const SquareMatrix<ValueType_, Size_, IsRowMajor_>& A) const -> CovarianceMatrixFactored
{
  CovarianceMatrixFactored cov{*this};
  cov.apaT(A);
  return cov;
}

template <typename ValueType_, sint32 Size_>
template <sint32 SizeQ_>
inline void CovarianceMatrixFactored<ValueType_, Size_>::thornton(const SquareMatrix<ValueType_, Size_, true>&   Phi,
                                                                  const Matrix<ValueType_, Size_, SizeQ_, true>& G,
                                                                  const DiagonalMatrix<ValueType_, SizeQ_>&      Q)
{
  math::ModifiedGramSchmidt<ValueType_, Size_>::run(_u, _d, Phi, G, Q);
  assert(_u.isUnitUpperTriangular() && "Bad triangular matrix not fullfilling the constraint IsUnitUpperTriangular");
  assert(_d.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
}

template <typename ValueType_, sint32 Size_>
inline void CovarianceMatrixFactored<ValueType_, Size_>::rank1Update(const ValueType_ c, const Vector<ValueType_, Size_>& x)
{
  math::Rank1Update<ValueType_, Size_, true>::run(_u, _d, c, x);

  assert(_u.isUnitUpperTriangular() && "Bad triangular matrix not fullfilling the constraint IsUnitUpperTriangular");
  assert(_d.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
}

template <typename ValueType_, sint32 Size_>
inline void CovarianceMatrixFactored<ValueType_, Size_>::setVariance(const sint32 idx, const ValueType_ val)
{
  assert(val > static_cast<ValueType_>(0.0) && "Expected variance value greater than 0.0");
  auto A                = SquareMatrix<ValueType_, Size_, true>::Identity();
  A.at_unsafe(idx, idx) = static_cast<ValueType_>(0.0);
  apaT(A);
  _d.at_unsafe(idx) = val;
  assert(_u.isUnitUpperTriangular() && "Bad triangular matrix not fullfilling the constraint IsUnitUpperTriangular");
  assert(_d.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
}

template <typename ValueType_, sint32 Size_>
template <sint32 SrcSize_, sint32 SrcCount_>
inline void CovarianceMatrixFactored<ValueType_, Size_>::fill(const CovarianceMatrixFactored<ValueType_, SrcSize_>& other)
{
  _u.template setBlock<SrcSize_, SrcCount_, 0, 0, 0, 0>(other._u);
  _d.template setBlock<SrcSize_, SrcCount_, 0, 0>(other._d);
  assert(_u.isUnitUpperTriangular() && "Bad triangular matrix not fullfilling the constraint IsUnitUpperTriangular");
  assert(_d.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
}

template <typename ValueType_, sint32 Size_>
inline void CovarianceMatrixFactored<ValueType_, Size_>::D(const sint32 idx, const ValueType_ val)
{
  assert(val > static_cast<ValueType_>(0.0) && "Expected variance value greater than 0.0");
  _d.at_unsafe(idx) = val;
}
} // namespace math
} // namespace tracking

#endif // D68AD8A7_E600_4155_9580_2BA4AE63E9D4
