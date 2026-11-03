#ifndef E4324F70_8D26_4E47_B84E_1A44466A0FBB
#define E4324F70_8D26_4E47_B84E_1A44466A0FBB

#include "math/linalg/covariance_matrix_full.h"

#include "math/linalg/errors.h"
#include "math/linalg/modified_gram_schmidt.hpp" // IWYU pragma: keep -- Weighted factorization.
#include "math/linalg/rank1_update.hpp"          // IWYU pragma: keep -- Signed modifications.
#include "math/linalg/square_matrix.hpp"         // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp"     // IWYU pragma: keep

namespace tracking
{
namespace math
{

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFull<ValueType_, Size_>::FromDiagonal(const DiagonalMatrix<ValueType_, Size_>& diag) -> CovarianceMatrixFull
{
  assert(diag.isPositiveDefinite() && "Bad diagonal matrix not fullfilling the constraint isPositiveDefinite");
  return CovarianceMatrixFull{diag};
}

template <typename ValueType_, sint32 Size_>
inline auto CovarianceMatrixFull<ValueType_, Size_>::inverse() const -> tl::expected<CovarianceMatrixFull, Errors>
{
  const auto retVal = BaseSquareMatrix::decomposeLLT();
  if (retVal.has_value())
  {
    const auto& L = *retVal;
    // A * Ainv = eye(n,n) with A=L*L' from Cholesky decomposition
    // L*(L'*Ainv) = eye(n,n)
    // L*u = eye(n,n)  -> solve for u using forward substitution on each column vector of eye(n,n)
    const auto u = L.solve(CovarianceMatrixFull::Identity());
    // L'*Ainv = u     -> solve for Ainv using backward substitution
    math::SquareMatrix<ValueType_, Size_, true> cov{L.transpose().solve(u)};
    cov.symmetrize();
    return CovarianceMatrixFull{std::move(cov)};
  }
  return tl::unexpected<Errors>{retVal.error()};
}

template <typename ValueType_, sint32 Size_>
template <bool IsRowMajor_>
inline void CovarianceMatrixFull<ValueType_, Size_>::apaT(const tracking::math::SquareMatrix<ValueType_, Size_, IsRowMajor_>& A)
{
  assert(this->isSymmetric() && "Covariance currently not symmetric");
  // Stage 1: AP = A*P in full - every row of AP is needed to compute any output pair below - O(n^3)
  const auto AP = A * (*this);

  // Stage 2: only the upper triangle of AP*A^T is needed, mirrored into the lower triangle - O(n^3/2)
  BaseSquareMatrix cov{};
  for (sint32 i = 0; i < Size_; ++i)
  {
    for (sint32 j = i; j < Size_; ++j)
    {
      auto element = static_cast<ValueType_>(0);
      for (sint32 k = 0; k < Size_; ++k)
      {
        element += AP.at_unsafe(i, k) * A.at_unsafe(j, k);
      }
      // construct symmetric covariance matrix by filling both upper and lower triangle
      cov.at_unsafe(i, j) = element;
      cov.at_unsafe(j, i) = element;
    }
  }
  *this = CovarianceMatrixFull{std::move(cov)};
}

template <typename ValueType_, sint32 Size_>
template <bool IsRowMajor_>
[[nodiscard]] inline auto CovarianceMatrixFull<ValueType_, Size_>::apaT(
    const tracking::math::SquareMatrix<ValueType_, Size_, IsRowMajor_>& A) const -> CovarianceMatrixFull
{
  auto copy(*this);
  copy.apaT(A);
  return copy;
}

template <typename ValueType_, sint32 Size_>
inline void CovarianceMatrixFull<ValueType_, Size_>::rank1Update(const ValueType_ c, const Vector<ValueType_, Size_>& x)
{
  assert(this->isSymmetric() && "Covariance currently not symmetric");
  // only the upper triangle of c*x*x' is accumulated; the lower triangle is mirrored to keep
  // the covariance exactly symmetric
  for (sint32 i = 0; i < Size_; ++i)
  {
    for (sint32 j = i; j < Size_; ++j)
    {
      BaseSquareMatrix::at_unsafe(i, j) += c * x.at_unsafe(i) * x.at_unsafe(j);
      BaseSquareMatrix::at_unsafe(j, i) = BaseSquareMatrix::at_unsafe(i, j);
    }
  }
}

template <typename ValueType_, sint32 Size_>
inline void CovarianceMatrixFull<ValueType_, Size_>::setVariance(const sint32 idx, const ValueType_ val)
{
  constexpr auto zero = static_cast<ValueType_>(0.0);
  for (sint32 j = 0; j < Size_; ++j)
  {
    BaseSquareMatrix::at_unsafe(idx, j) = zero;
    BaseSquareMatrix::at_unsafe(j, idx) = zero;
  }
  BaseSquareMatrix::at_unsafe(idx, idx) = val;
}

namespace detail
{
/// \brief Compose a full-policy result from factors, mirroring each upper element exactly.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Full matrix, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] u Unit upper factor.
/// \param[in] d Strictly positive diagonal.
template <typename T, sint32 N>
auto composeUpper_checked(CovarianceMatrixFull<T, N>&                output,
                          NumericalReport<T>&                        report,
                          const TriangularMatrix<T, N, false, true>& u,
                          const DiagonalMatrix<T, N>&                d) -> tl::expected<void, Errors>
{
  CovarianceMatrixFull<T, N> candidate{};
  for (sint32 i = 0; i < N; ++i)
  {
    if (u.at_unsafe(i, i) != T{1})
    {
      return report.reject(NumericalStage::conversion, Errors::matrix_not_unit_upper_triangular);
    }
    for (sint32 j = i; j < N; ++j)
    {
      T value{};
      for (sint32 k = j; k < N; ++k)
      {
        if (!std::isfinite(u.at_unsafe(i, k)) || !std::isfinite(u.at_unsafe(j, k)) || !std::isfinite(d.at_unsafe(k)))
        {
          return report.reject(NumericalStage::conversion, Errors::nonfinite_input);
        }
        if (d.at_unsafe(k) <= T{0})
        {
          return report.reject(NumericalStage::conversion, Errors::matrix_not_positive_definite);
        }
        value += u.at_unsafe(i, k) * d.at_unsafe(k) * u.at_unsafe(j, k);
      }
      if (!std::isfinite(value))
      {
        return report.reject(NumericalStage::conversion, Errors::nonfinite_arithmetic);
      }
      candidate.at_unsafe(i, j) = value;
      candidate.at_unsafe(j, i) = value;
    }
  }
  output           = candidate;
  report.committed = true;
  return {};
}
} // namespace detail

template <typename ValueType_, sint32 Size_>
template <sint32 Columns>
auto CovarianceMatrixFull<ValueType_, Size_>::assignWeighted_checked(NumericalReport<ValueType_>&                    report,
                                                                     const Matrix<ValueType_, Size_, Columns, true>& columns,
                                                                     const DiagonalMatrix<ValueType_, Columns>&      weights,
                                                                     const NumericalOptions<ValueType_>&             options)
    -> tl::expected<void, Errors>
{
  TriangularMatrix<ValueType_, Size_, false, true> u{};
  DiagonalMatrix<ValueType_, Size_>                d{};
  auto status = ModifiedGramSchmidt<ValueType_, Size_>::run_checked(u, d, report, columns, weights, options);
  if (!status)
  {
    return status;
  }
  return detail::composeUpper_checked(*this, report, u, d);
}

template <typename ValueType_, sint32 Size_>
auto CovarianceMatrixFull<ValueType_, Size_>::rank1Update_checked(NumericalReport<ValueType_>&        report,
                                                                  ValueType_                          weight,
                                                                  const Vector<ValueType_, Size_>&    column,
                                                                  const NumericalOptions<ValueType_>& options)
    -> tl::expected<void, Errors>
{
  TriangularMatrix<ValueType_, Size_, false, true> u{};
  DiagonalMatrix<ValueType_, Size_>                d{};
  // Initial matrices are always validated strictly, even when recovery is enabled.
  auto status = this->decomposeUDUT_checked(u, d, report);
  if (!status)
  {
    return status;
  }
  status = Rank1Update<ValueType_, Size_, true>::run_checked(u, d, report, weight, column, options);
  if (!status)
  {
    return status;
  }
  return detail::composeUpper_checked(*this, report, u, d);
}

} // namespace math
} // namespace tracking

#endif // E4324F70_8D26_4E47_B84E_1A44466A0FBB
