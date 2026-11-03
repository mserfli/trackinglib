#ifndef BB251A7C_F2DC_4075_B478_BA5931DF6CEC
#define BB251A7C_F2DC_4075_B478_BA5931DF6CEC

#include "math/linalg/modified_gram_schmidt.h"

#include "math/linalg/diagonal_matrix.hpp"   // IWYU pragma: keep
#include "math/linalg/matrix.hpp"            // IWYU pragma: keep
#include "math/linalg/rank1_update.hpp"      // IWYU pragma: keep -- Signed weighted factorization.
#include "math/linalg/square_matrix.hpp"     // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp" // IWYU pragma: keep
#include "math/linalg/vector.hpp"            // IWYU pragma: keep -- Signed column storage.

namespace tracking
{
namespace math
{
namespace detail
{
/// \brief Check column and weight inputs before weighted factorization.
/// \tparam T Scalar.
/// \tparam N Row count.
/// \tparam C Column count.
/// \param[in,out] report Diagnostics.
/// \param[in] columns Original columns.
/// \param[in] weights Signed weights.
/// \param[in] semidefinite Noise requires nonnegative weights.
template <typename T, sint32 N, sint32 C>
auto validateWeightedColumns(NumericalReport<T>&          report,
                             const Matrix<T, N, C, true>& columns,
                             const DiagonalMatrix<T, C>&  weights,
                             bool                         semidefinite) -> tl::expected<void, Errors>
{
  for (sint32 k = 0; k < C; ++k)
  {
    if (!std::isfinite(weights.at_unsafe(k)))
    {
      return report.reject(NumericalStage::factorization, Errors::nonfinite_input);
    }
    if (semidefinite && weights.at_unsafe(k) < T{0})
    {
      return report.reject(NumericalStage::factorization, Errors::matrix_not_positive_definite);
    }
    for (sint32 i = 0; i < N; ++i)
    {
      if (!std::isfinite(columns.at_unsafe(i, k)))
      {
        return report.reject(NumericalStage::factorization, Errors::nonfinite_input);
      }
    }
  }
  return {};
}
/// \brief Remove one row projection from all selected columns.
/// \tparam Checked Select positive weights and finite validation.
/// \tparam T Scalar.
/// \tparam N Row count.
/// \tparam C Column count.
/// \param[in,out] work Orthogonalization scratch.
/// \param[in,out] report Diagnostics.
/// \param[in] weights Column weights.
/// \param[in] row Projecting row.
/// \param[in] target Row being projected.
/// \param[in] coefficient Upper factor entry.
template <bool Checked, typename T, sint32 N, sint32 C>
auto subtractWeightedProjection(Matrix<T, N, C, true>&      work,
                                NumericalReport<T>&         report,
                                const DiagonalMatrix<T, C>& weights,
                                sint32                      row,
                                sint32                      target,
                                T                           coefficient) -> tl::expected<void, Errors>
{
  for (sint32 k = 0; k < C; ++k)
  {
    if (!Checked || weights.at_unsafe(k) > T{0})
    {
      work.at_unsafe(target, k) -= coefficient * work.at_unsafe(row, k);
      if (Checked && !std::isfinite(work.at_unsafe(target, k)))
      {
        return report.reject(NumericalStage::factorization, Errors::nonfinite_arithmetic);
      }
    }
  }
  return {};
}
/// \brief Project remaining rows off one positive-weight row, preserving zero noise rank.
/// \tparam Checked Enable signed-weight selection and validation.
/// \tparam T Scalar.
/// \tparam N Row count.
/// \tparam C Column count.
/// \param[in,out] u Upper factor candidate.
/// \param[in,out] work Weighted orthogonalization scratch.
/// \param[in,out] report Diagnostics.
/// \param[in] weights Signed weights; only positive weights participate here.
/// \param[in] row Current row.
/// \param[in] pivot Current row variance.
template <bool Checked, typename T, sint32 N, sint32 C>
auto projectWeightedRow(TriangularMatrix<T, N, false, true>& u,
                        Matrix<T, N, C, true>&               work,
                        NumericalReport<T>&                  report,
                        const DiagonalMatrix<T, C>&          weights,
                        sint32                               row,
                        T                                    pivot) -> tl::expected<void, Errors>
{
  for (sint32 j = 0; j < row; ++j)
  {
    T cross{};
    for (sint32 k = 0; k < C; ++k)
    {
      if (!Checked || weights.at_unsafe(k) > T{0})
      {
        cross += work.at_unsafe(row, k) * weights.at_unsafe(k) * work.at_unsafe(j, k);
      }
    }
    if (Checked && !std::isfinite(cross))
    {
      return report.reject(NumericalStage::factorization, Errors::nonfinite_arithmetic);
    }
    if (Checked && pivot == T{0} && cross != T{0})
    {
      return report.reject(NumericalStage::factorization, Errors::matrix_not_positive_definite);
    }
    u.at_unsafe(j, row) = pivot == T{0} ? T{0} : cross / pivot;
    if (Checked && !std::isfinite(u.at_unsafe(j, row)))
    {
      return report.reject(NumericalStage::factorization, Errors::nonfinite_arithmetic);
    }
    auto status = subtractWeightedProjection<Checked>(work, report, weights, row, j, u.at_unsafe(j, row));
    if (!status)
    {
      return status;
    }
  }
  return {};
}
/// \brief Shared Thornton weighted orthogonalization, preserving legacy sum and projection order.
/// \tparam Checked Use strict/bounded validation or original pivot clamping.
/// \tparam T Scalar.
/// \tparam N Row count.
/// \tparam C Column count.
/// \param[out] u Upper factor candidate.
/// \param[out] d Diagonal candidate.
/// \param[in,out] report Diagnostics.
/// \param[in] columns State/deviation/noise columns in accumulation order.
/// \param[in] weights Legacy weights or positive subset of signed checked weights.
/// \param[in] options Recovery limits.
/// \param[in] semidefinite Preserve exact zero noise pivots.
template <bool Checked, typename T, sint32 N, sint32 C>
auto factorWeightedPositive(TriangularMatrix<T, N, false, true>& u,
                            DiagonalMatrix<T, N>&                d,
                            NumericalReport<T>&                  report,
                            const Matrix<T, N, C, true>&         columns,
                            const DiagonalMatrix<T, C>&          weights,
                            const NumericalOptions<T>&           options,
                            bool                                 semidefinite) -> tl::expected<void, Errors>
{
  auto work = columns;
  u.setIdentity();
  for (sint32 i = N - 1; i >= 0; --i)
  {
    T sigma{};
    for (sint32 k = 0; k < C; ++k)
    {
      if (!Checked || weights.at_unsafe(k) > T{0})
      {
        sigma += (work.at_unsafe(i, k) * work.at_unsafe(i, k)) * weights.at_unsafe(k);
      }
    }
    if constexpr (Checked)
    {
      auto status = checkedPivot(sigma, report, sigma, N, i, NumericalStage::factorization, options, semidefinite);
      if (!status)
      {
        return status;
      }
    }
    else
    {
      sigma = std::max(sigma, std::numeric_limits<T>::epsilon());
    }
    d.at_unsafe(i) = sigma;
    auto status    = projectWeightedRow<Checked>(u, work, report, weights, i, sigma);
    if (!status)
    {
      return status;
    }
  }
  return {};
}
/// \brief Apply negative columns only after all positive-weight moments were factored.
/// \tparam T Scalar.
/// \tparam N Row count.
/// \tparam C Column count.
/// \param[in,out] u Upper factor candidate.
/// \param[in,out] d Diagonal candidate.
/// \param[in,out] report Diagnostics.
/// \param[in] columns Original deviation columns.
/// \param[in] weights Signed weights.
/// \param[in] options Recovery limits.
template <typename T, sint32 N, sint32 C>
auto applyNegativeColumns(TriangularMatrix<T, N, false, true>& u,
                          DiagonalMatrix<T, N>&                d,
                          NumericalReport<T>&                  report,
                          const Matrix<T, N, C, true>&         columns,
                          const DiagonalMatrix<T, C>&          weights,
                          const NumericalOptions<T>&           options) -> tl::expected<void, Errors>
{
  for (sint32 k = 0; k < C; ++k)
  {
    if (weights.at_unsafe(k) < T{0})
    {
      Vector<T, N> column{};
      for (sint32 i = 0; i < N; ++i)
      {
        column.at_unsafe(i) = columns.at_unsafe(i, k);
      }
      auto status = Rank1Update<T, N, true>::run_checked(u, d, report, weights.at_unsafe(k), column, options);
      if (!status)
      {
        return status;
      }
    }
  }
  return {};
}
} // namespace detail

template <typename ValueType_, sint32 Size_>
void ModifiedGramSchmidt<ValueType_, Size_>::run(TriangularMatrix<ValueType_, Size_, false, true>& u,
                                                 DiagonalMatrix<ValueType_, Size_>&                d,
                                                 const SquareMatrix<ValueType_, Size_, true>&      Phi)
{
  const auto                  columns = Phi * u;
  const auto                  weights = d;
  NumericalReport<ValueType_> report{};
  static_cast<void>(detail::factorWeightedPositive<false>(u, d, report, columns, weights, NumericalOptions<ValueType_>{}, false));
}

template <typename ValueType_, sint32 Size_>
template <sint32 SizeQ_>
void ModifiedGramSchmidt<ValueType_, Size_>::run(TriangularMatrix<ValueType_, Size_, false, true>& u,
                                                 DiagonalMatrix<ValueType_, Size_>&                d,
                                                 const SquareMatrix<ValueType_, Size_, true>&      Phi,
                                                 const Matrix<ValueType_, Size_, SizeQ_, true>&    G,
                                                 const DiagonalMatrix<ValueType_, SizeQ_>&         Q)
{
  const auto                                      propagated = Phi * u;
  Matrix<ValueType_, Size_, Size_ + SizeQ_, true> columns{};
  DiagonalMatrix<ValueType_, Size_ + SizeQ_>      weights{};
  for (sint32 k = 0; k < Size_ + SizeQ_; ++k)
  {
    weights.at_unsafe(k) = k < Size_ ? d.at_unsafe(k) : Q.at_unsafe(k - Size_);
    for (sint32 i = 0; i < Size_; ++i)
    {
      columns.at_unsafe(i, k) = k < Size_ ? propagated.at_unsafe(i, k) : G.at_unsafe(i, k - Size_);
    }
  }
  NumericalReport<ValueType_> report{};
  static_cast<void>(detail::factorWeightedPositive<false>(u, d, report, columns, weights, NumericalOptions<ValueType_>{}, false));
}

template <typename ValueType_, sint32 Size_>
template <sint32 Columns>
auto ModifiedGramSchmidt<ValueType_, Size_>::run_checked(TriangularMatrix<ValueType_, Size_, false, true>& u,
                                                         DiagonalMatrix<ValueType_, Size_>&                d,
                                                         NumericalReport<ValueType_>&                      report,
                                                         const Matrix<ValueType_, Size_, Columns, true>&   columns,
                                                         const DiagonalMatrix<ValueType_, Columns>&        weights,
                                                         const NumericalOptions<ValueType_>&               options,
                                                         bool semidefinite) -> tl::expected<void, Errors>
{
  if (!detail::validOptions(options))
  {
    return report.reject(NumericalStage::factorization, Errors::invalid_numerical_policy);
  }
  auto status = detail::validateWeightedColumns(report, columns, weights, semidefinite);
  if (!status)
  {
    return status;
  }
  auto                              candidateU = TriangularMatrix<ValueType_, Size_, false, true>::Identity();
  DiagonalMatrix<ValueType_, Size_> candidateD{};
  status = detail::factorWeightedPositive<true>(candidateU, candidateD, report, columns, weights, options, semidefinite);
  if (!status)
  {
    return status;
  }
  status = detail::applyNegativeColumns(candidateU, candidateD, report, columns, weights, options);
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

#endif // BB251A7C_F2DC_4075_B478_BA5931DF6CEC
