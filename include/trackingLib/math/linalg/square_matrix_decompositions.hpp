#ifndef C5DC5CCE_5C5B_4EAF_813E_3F6FEDDF09FA
#define C5DC5CCE_5C5B_4EAF_813E_3F6FEDDF09FA

#include "math/analysis/functions.h"
#include "math/linalg/diagonal_matrix.hpp"
#include "math/linalg/matrix_column_view.hpp"
#include "math/linalg/matrix_row_view.hpp" // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp"

namespace tracking
{
namespace math
{

// Forward declaration to prevent cyclic includes
template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
class SquareMatrix;

// Householder QR decomposition
template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
inline auto SquareMatrix<ValueType_, Size_, IsRowMajor_>::householderQR() const
    -> std::pair<SquareMatrix, TriangularMatrix<ValueType_, Size_, false, IsRowMajor_>>
{
  // implementation based on https://www.cs.cornell.edu/~bindel/class/cs6210-f09/lec18.pdf

  // Initially, Q is an identity matrix because no orthogonal transformations have been applied yet.
  SquareMatrix Q{SquareMatrix::Identity()};
  // Initializes the upper triangular matrix R as a copy of the input matrix. This is the matrix
  // that will be transformed to become upper triangular.
  SquareMatrix R{*this};

  // scale to reduce numerical issues
  const auto [min, max]  = R.minmax();
  const auto scaleFactor = std::abs(min) > std::abs(max) ? min : max;
  R /= scaleFactor;

  using ColumnVector = Vector<ValueType_, Size_>;
  static ColumnVector w{};
  for (auto j = 0; j < Size_; ++j)
  {
    // Extract Size_-j rows of the j-th column as a Vector starting in row j.
    w.setBlock(Size_ - j, 1, j, j, j, 0, R);
    for (auto k = 0; k < j; ++k)
    {
      // set unused values to zero
      w.at_unsafe(k) = static_cast<ValueType_>(0);
    }

    // clamp: a zero (or near-zero) column here means R's remaining submatrix is already
    // rank-deficient in this direction; treat it as a no-op reflection (w becomes e_j below)
    // instead of dividing by zero, mirroring decomposeUDUT's pivot clamp
    const ValueType_ normx = std::max(w.norm(), std::numeric_limits<ValueType_>::epsilon());
    // Determines the sign of the j-th diagonal element of R.
    const ValueType_ sign =
        (R.at_unsafe(j, j) < static_cast<ValueType_>(0)) ? static_cast<ValueType_>(1) : static_cast<ValueType_>(-1);
    const ValueType_ u1  = R.at_unsafe(j, j) - sign * normx;
    const ValueType_ tau = -sign * u1 / normx; // Computes the parameter tau for the Householder transformation.

    w /= u1;                                                                  // Computes the Householder vector w.
    w.at_unsafe(j)   = static_cast<ValueType_>(1);                            // Sets the j-th row of w to 1 for convenience.
    const auto wView = MatrixColumnView<ValueType_, Size_, 1, true>(w, 0, j); // create view starting in j-th row

    // Update R using the Householder transformation
    for (auto i = j; i < Size_; ++i) // cols
    {
      // R(j:end, i) = R(j:end, i) - tau * w * (w' * R(j:end, i));
      const auto tau_dotRw = tau * (MatrixColumnView<ValueType_, Size_, Size_, IsRowMajor_>(R, i, j) * wView);
      for (auto k = j; k < Size_; ++k) // rows
      {
        R.at_unsafe(k, i) -= tau_dotRw * wView.at_unsafe(k - j);
      }
    }

    // Update Q using the Householder transformation
    for (auto i = 0; i < Size_; ++i) // rows
    {
      // Q(i,j:end) = Q(i,j:end) - tau * (Q(i,j:end) * w) * w';
      const auto tau_dotQw = tau * (MatrixRowView<ValueType_, Size_, Size_, IsRowMajor_>(Q, i, j) * wView);
      for (auto k = j; k < Size_; ++k) // cols
      {
        Q.at_unsafe(i, k) -= tau_dotQw * wView.at_unsafe(k - j);
      }
    }
  }
  auto triuR = TriangularMatrix<ValueType_, Size_, false, IsRowMajor_>{std::move(R)};
  triuR *= scaleFactor;
  return std::make_pair(std::move(Q), std::move(triuR));
}

// LLT decomposition
template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
inline auto SquareMatrix<ValueType_, Size_, IsRowMajor_>::decomposeLLT() const noexcept
    -> tl::expected<TriangularMatrix<ValueType_, Size_, true, IsRowMajor_>, Errors>
{
  // TODO(matthias): optimization - for small sizes (Size_ <= 10), leverage compile-time features
  // like constexpr computations where possible; add condition number checks for diagnostics
  if (hasStrictlyPositiveDiagonalElems()) // fail fast
  {
    if (isSymmetric()) // fail fast
    {
      TriangularMatrix<ValueType_, Size_, true, IsRowMajor_> L{};
      for (auto j = 0; j < Size_; ++j)
      {
        ValueType_ sum = this->at_unsafe(j, j);
        for (auto k = 0; k < j; ++k)
        {
          sum -= math::pow<2>(L.at_unsafe(j, k));
        }
        if (!(sum > static_cast<ValueType_>(0))) // catches <= 0 and NaN, unlike sum <= 0
        {
          return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
        }
        L.at_unsafe(j, j) = std::sqrt(sum);

        for (auto i = j + 1; i < Size_; ++i)
        {
          sum = this->at_unsafe(i, j);
          for (auto k = 0; k < j; ++k)
          {
            sum -= L.at_unsafe(i, k) * L.at_unsafe(j, k);
          }
          L.at_unsafe(i, j) = sum / L.at_unsafe(j, j);
        }
      }
      return std::move(L);
    }
    return tl::unexpected<Errors>{Errors::matrix_not_symmetric};
  }
  return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
}

// LDLT decomposition
template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
inline auto SquareMatrix<ValueType_, Size_, IsRowMajor_>::decomposeLDLT() const
    -> tl::expected<std::pair<TriangularMatrix<ValueType_, Size_, true, IsRowMajor_>, DiagonalMatrix<ValueType_, Size_>>, Errors>
{
  if (isSymmetric())
  {
    if (hasStrictlyPositiveDiagonalElems())
    {
      TriangularMatrix<ValueType_, Size_, true, IsRowMajor_> L{};
      DiagonalMatrix<ValueType_, Size_>                      D{};
      for (auto j = 0; j < Size_; ++j)
      {
        ValueType_ sum = this->at_unsafe(j, j);
        for (auto k = 0; k < j; ++k)
        {
          sum -= D.at_unsafe(k) * L.at_unsafe(j, k) * L.at_unsafe(j, k);
        }
        if (!(sum > static_cast<ValueType_>(0))) // catches <= 0 and NaN, mirrors decomposeLLT
        {
          return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
        }
        D.at_unsafe(j)    = sum;
        L.at_unsafe(j, j) = static_cast<ValueType_>(1);

        for (auto i = j + 1; i < Size_; ++i)
        {
          sum = this->at_unsafe(i, j);
          for (auto k = 0; k < j; ++k)
          {
            sum -= D.at_unsafe(k) * L.at_unsafe(i, k) * L.at_unsafe(j, k);
          }
          L.at_unsafe(i, j) = sum / D.at_unsafe(j);
        }
      }
      return std::make_pair(std::move(L), std::move(D));
    }
    return tl::unexpected<Errors>{Errors::matrix_not_positive_definite};
  }
  return tl::unexpected<Errors>{Errors::matrix_not_symmetric};
}

namespace detail
{
/// \brief Store an eliminated UD entry using the selected pivot policy.
/// \tparam Checked Enable validation or preserve legacy arithmetic.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \tparam RowMajor Storage layout.
/// \param[in,out] u Upper candidate.
/// \param[in,out] d Diagonal candidate.
/// \param[in,out] report Diagnostics.
/// \param[in] sigma Eliminated entry.
/// \param[in] scale Sum of absolute pivot terms.
/// \param[in] row Entry row.
/// \param[in] col Entry column.
/// \param[in] options Recovery limits.
/// \param[in] semidefinite Preserve exact zero noise pivots.
template <bool Checked, typename T, sint32 N, bool RowMajor>
auto storeUpperEntry(TriangularMatrix<T, N, false, RowMajor>& u,
                     DiagonalMatrix<T, N>&                    d,
                     NumericalReport<T>&                      report,
                     T                                        sigma,
                     T                                        scale,
                     sint32                                   row,
                     sint32                                   col,
                     const NumericalOptions<T>&               options,
                     bool                                     semidefinite) -> tl::expected<void, Errors>
{
  if constexpr (Checked)
  {
    if (!std::isfinite(sigma))
    {
      return report.reject(NumericalStage::decomposition, Errors::nonfinite_arithmetic);
    }
  }
  if (row == col)
  {
    if constexpr (Checked)
    {
      auto status = checkedPivot(sigma, report, scale, N, col, NumericalStage::decomposition, options, semidefinite);
      if (!status)
      {
        return status;
      }
      d.at_unsafe(col) = sigma;
    }
    else
    {
      d.at_unsafe(col) = std::max(sigma, std::numeric_limits<T>::epsilon());
    }
    u.at_unsafe(col, col) = static_cast<T>(1.0);
  }
  else
  {
    if constexpr (Checked)
    {
      if (d.at_unsafe(col) == T{0} && sigma != T{0})
      {
        return report.reject(NumericalStage::decomposition, Errors::matrix_not_positive_definite);
      }
      u.at_unsafe(row, col) = d.at_unsafe(col) == T{0} ? T{0} : sigma / d.at_unsafe(col);
      if (!std::isfinite(u.at_unsafe(row, col)))
      {
        return report.reject(NumericalStage::decomposition, Errors::nonfinite_arithmetic);
      }
    }
    else
    {
      u.at_unsafe(row, col) = sigma / d.at_unsafe(col);
    }
  }
  return {};
}
/// \brief Shared reverse UD elimination, retaining the legacy evaluation order.
/// \tparam Checked Enable finite and bounded-pivot validation.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \tparam RowMajor Storage layout.
/// \param[out] u Upper factor scratch.
/// \param[out] d Diagonal factor scratch.
/// \param[in,out] report Diagnostics.
/// \param[in] matrix Matrix to factor.
/// \param[in] options Recovery limits.
/// \param[in] semidefinite Allow exact zero noise pivots.
template <bool Checked, typename T, sint32 N, bool RowMajor>
auto decomposeUpper(TriangularMatrix<T, N, false, RowMajor>& u,
                    DiagonalMatrix<T, N>&                    d,
                    NumericalReport<T>&                      report,
                    const SquareMatrix<T, N, RowMajor>&      matrix,
                    const NumericalOptions<T>&               options,
                    bool                                     semidefinite) -> tl::expected<void, Errors>
{
  for (sint32 j = N - 1; j >= 0; --j)
  {
    for (sint32 i = j; i >= 0; --i)
    {
      T sigma = matrix.at_unsafe(i, j);
      T scale = std::abs(sigma);
      for (sint32 k = j + 1; k < N; ++k)
      {
        const T term = u.at_unsafe(i, k) * d.at_unsafe(k) * u.at_unsafe(j, k);
        sigma -= term;
        if constexpr (Checked)
        {
          scale += std::abs(term);
        }
      }
      auto status = storeUpperEntry<Checked>(u, d, report, sigma, scale, i, j, options, semidefinite);
      if (!status)
      {
        return status;
      }
    }
  }
  return {};
}
} // namespace detail

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
inline auto SquareMatrix<ValueType_, Size_, IsRowMajor_>::decomposeUDUT() const noexcept
    -> tl::expected<std::pair<TriangularMatrix<ValueType_, Size_, false, IsRowMajor_>, DiagonalMatrix<ValueType_, Size_>>, Errors>
{
  if (!isSymmetric())
  {
    return tl::unexpected<Errors>{Errors::matrix_not_symmetric};
  }
  TriangularMatrix<ValueType_, Size_, false, IsRowMajor_> u{};
  DiagonalMatrix<ValueType_, Size_>                       d{};
  NumericalReport<ValueType_>                             report{};
  static_cast<void>(detail::decomposeUpper<false>(u, d, report, *this, NumericalOptions<ValueType_>{}, false));
  return std::make_pair(std::move(u), std::move(d));
}

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
auto SquareMatrix<ValueType_, Size_, IsRowMajor_>::decomposeUDUT_checked(
    TriangularMatrix<ValueType_, Size_, false, IsRowMajor_>& u,
    DiagonalMatrix<ValueType_, Size_>&                       d,
    NumericalReport<ValueType_>&                             report,
    const NumericalOptions<ValueType_>&                      options,
    bool                                                     semidefinite) const -> tl::expected<void, Errors>
{
  if (!detail::validOptions(options))
  {
    return report.reject(NumericalStage::decomposition, Errors::invalid_numerical_policy);
  }
  for (sint32 i = 0; i < Size_; ++i)
  {
    for (sint32 j = 0; j < Size_; ++j)
    {
      if (!std::isfinite(this->at_unsafe(i, j)))
      {
        return report.reject(NumericalStage::decomposition, Errors::nonfinite_input);
      }
      if (this->at_unsafe(i, j) != this->at_unsafe(j, i))
      {
        return report.reject(NumericalStage::decomposition, Errors::matrix_not_symmetric);
      }
    }
  }
  TriangularMatrix<ValueType_, Size_, false, IsRowMajor_> candidateU{};
  DiagonalMatrix<ValueType_, Size_>                       candidateD{};
  auto status = detail::decomposeUpper<true>(candidateU, candidateD, report, *this, options, semidefinite);
  if (!status)
  {
    return status;
  }
  u                = candidateU;
  d                = candidateD;
  report.committed = true;
  return {};
}

} // namespace math
} // namespace tracking

#endif // C5DC5CCE_5C5B_4EAF_813E_3F6FEDDF09FA
