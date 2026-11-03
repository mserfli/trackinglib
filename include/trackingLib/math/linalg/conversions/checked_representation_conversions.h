#ifndef TRACKINGLIB_CHECKED_REPRESENTATION_CONVERSIONS_H
#define TRACKINGLIB_CHECKED_REPRESENTATION_CONVERSIONS_H
#include "base/first_include.h"                       // IWYU pragma: keep
#include "math/linalg/covariance_matrix_factored.hpp" // IWYU pragma: keep -- Template definitions.
#include "math/linalg/covariance_matrix_full.hpp"     // IWYU pragma: keep -- Template definitions.
#include "math/linalg/modified_gram_schmidt.hpp"      // IWYU pragma: keep -- Template definitions.
#include "math/linalg/vector.hpp"                     // IWYU pragma: keep -- Template definitions.
#include <cmath>
namespace tracking
{
namespace math
{
namespace conversions
{
/// \brief Checked full-to-factor conversion; strict by default.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Factors, unchanged on error.
/// \param[in,out] report Diagnostic accumulator.
/// \param[in] input Full symmetric matrix.
/// \param[in] options Recovery limits; initial priors must use strict defaults.
template <typename T, sint32 N>
auto FactoredFromFull(CovarianceMatrixFactored<T, N>&   output,
                      NumericalReport<T>&               report,
                      const CovarianceMatrixFull<T, N>& input,
                      const NumericalOptions<T>&        options = {}) -> tl::expected<void, Errors>
{
  TriangularMatrix<T, N, false, true> u{};
  DiagonalMatrix<T, N>                d{};
  auto                                status = input.decomposeUDUT_checked(u, d, report, options);
  if (!status)
  {
    return status;
  }
  output           = CovarianceMatrixFactored<T, N>{u, d};
  report.committed = true;
  return {};
}
/// \brief Compose factors with mirrored upper elements and finite checks, only for full-policy boundaries.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Full matrix, unchanged on error.
/// \param[in,out] report Diagnostic accumulator.
/// \param[in] input Positive factors.
template <typename T, sint32 N>
auto FullFromFactored(CovarianceMatrixFull<T, N>&           output,
                      NumericalReport<T>&                   report,
                      const CovarianceMatrixFactored<T, N>& input) -> tl::expected<void, Errors>
{
  return detail::composeUpper_checked(output, report, input.U(), input.D());
}
/// \brief Canonical U sqrt(D) root, preserving zero columns for internal semidefinite noise.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Canonical root, unchanged on error.
/// \param[in,out] report Diagnostics.
/// \param[in] u Unit upper factor.
/// \param[in] d Diagonal factor.
/// \param[in] semidefinite Allow exact zero pivots only for noise.
template <typename T, sint32 N>
auto RootFromFactors(Matrix<T, N, N, true>&                     output,
                     NumericalReport<T>&                        report,
                     const TriangularMatrix<T, N, false, true>& u,
                     const DiagonalMatrix<T, N>&                d,
                     bool                                       semidefinite = false) -> tl::expected<void, Errors>
{
  Matrix<T, N, N, true> candidate{};
  for (sint32 j = 0; j < N; ++j)
  {
    if (!std::isfinite(d.at_unsafe(j)))
    {
      return report.reject(NumericalStage::conversion, Errors::nonfinite_input);
    }
    if (d.at_unsafe(j) < T{0} || (!semidefinite && d.at_unsafe(j) == T{0}))
    {
      return report.reject(NumericalStage::conversion, Errors::matrix_not_positive_definite);
    }
    if (u.at_unsafe(j, j) != T{1})
    {
      return report.reject(NumericalStage::conversion, Errors::matrix_not_unit_upper_triangular);
    }
    for (sint32 i = 0; i <= j; ++i)
    {
      if (!std::isfinite(u.at_unsafe(i, j)))
      {
        return report.reject(NumericalStage::conversion, Errors::nonfinite_input);
      }
      candidate.at_unsafe(i, j) = u.at_unsafe(i, j) * std::sqrt(d.at_unsafe(j));
      if (!std::isfinite(candidate.at_unsafe(i, j)))
      {
        return report.reject(NumericalStage::conversion, Errors::nonfinite_arithmetic);
      }
    }
  }
  output           = candidate;
  report.committed = true;
  return {};
}
/// \brief Canonical covariance root from native factors, without reconstruction.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Canonical covariance root.
/// \param[in,out] report Diagnostics.
/// \param[in] input Proper moment factors.
template <typename T, sint32 N>
auto RootFromMoment(Matrix<T, N, N, true>&                output,
                    NumericalReport<T>&                   report,
                    const CovarianceMatrixFactored<T, N>& input) -> tl::expected<void, Errors>
{
  return RootFromFactors(output, report, input.U(), input.D());
}
/// \brief Canonical full-policy covariance root with strict prior validation.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Canonical covariance root.
/// \param[in,out] report Diagnostics.
/// \param[in] input Proper full moment covariance.
template <typename T, sint32 N>
auto RootFromMoment(Matrix<T, N, N, true>&            output,
                    NumericalReport<T>&               report,
                    const CovarianceMatrixFull<T, N>& input) -> tl::expected<void, Errors>
{
  CovarianceMatrixFactored<T, N> factors{};
  auto                           status = FactoredFromFull(factors, report, input);
  if (!status)
  {
    return status;
  }
  return RootFromMoment(output, report, factors);
}
/// \brief Inverse factors via U inverse-transpose D inverse-square-root, then weighted MGS.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Inverse factors, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] input Proper factors, validated strictly even in recovery mode.
/// \param[in] options Limits for arithmetic after prior validation.
template <typename T, sint32 N>
auto InverseFactorsFromFactors(CovarianceMatrixFactored<T, N>&       output,
                               NumericalReport<T>&                   report,
                               const CovarianceMatrixFactored<T, N>& input,
                               const NumericalOptions<T>&            options = {}) -> tl::expected<void, Errors>
{
  if (!detail::validOptions(options))
  {
    return report.reject(NumericalStage::conversion, Errors::invalid_numerical_policy);
  }
  Matrix<T, N, N, true> validation{};
  auto                  status = RootFromMoment(validation, report, input);
  if (!status)
  {
    return status;
  }
  Matrix<T, N, N, true> inverseRoot{};
  status = input.U().transpose().solve_checked(inverseRoot, report, SquareMatrix<T, N, true>::Identity());
  if (!status)
  {
    return status;
  }
  for (sint32 j = 0; j < N; ++j)
  {
    for (sint32 i = 0; i < N; ++i)
    {
      inverseRoot.at_unsafe(i, j) /= std::sqrt(input.D().at_unsafe(j));
      if (!std::isfinite(inverseRoot.at_unsafe(i, j)))
      {
        return report.reject(NumericalStage::conversion, Errors::nonfinite_arithmetic);
      }
    }
  }
  return output.assignWeighted_checked(report, inverseRoot, DiagonalMatrix<T, N>::Identity(), options);
}
/// \brief Multiply proper factors by a vector without dense reconstruction.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Product, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] input Vector.
/// \param[in] factors Validated proper factors.
template <typename T, sint32 N>
auto VectorFromFactorProduct(Vector<T, N>&                         output,
                             NumericalReport<T>&                   report,
                             const Vector<T, N>&                   input,
                             const CovarianceMatrixFactored<T, N>& factors) -> tl::expected<void, Errors>
{
  Vector<T, N> intermediate{};
  for (sint32 i = 0; i < N; ++i)
  {
    T value{};
    for (sint32 j = 0; j <= i; ++j)
    {
      if (!std::isfinite(input.at_unsafe(j)))
      {
        return report.reject(NumericalStage::conversion, Errors::nonfinite_input);
      }
      value += factors.U().at_unsafe(j, i) * input.at_unsafe(j);
    }
    intermediate.at_unsafe(i) = value * factors.D().at_unsafe(i);
    if (!std::isfinite(intermediate.at_unsafe(i)))
    {
      return report.reject(NumericalStage::conversion, Errors::nonfinite_arithmetic);
    }
  }
  Vector<T, N> candidate{};
  for (sint32 i = 0; i < N; ++i)
  {
    T value{};
    for (sint32 j = i; j < N; ++j)
    {
      value += factors.U().at_unsafe(i, j) * intermediate.at_unsafe(j);
    }
    if (!std::isfinite(value))
    {
      return report.reject(NumericalStage::conversion, Errors::nonfinite_arithmetic);
    }
    candidate.at_unsafe(i) = value;
  }
  output           = candidate;
  report.committed = true;
  return {};
}
/// \brief Canonical physical root from proper information factors, using only factor solves.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Canonical moment root.
/// \param[in,out] report Diagnostics.
/// \param[in] input Proper information factors.
template <typename T, sint32 N>
auto RootFromInformation(Matrix<T, N, N, true>&                output,
                         NumericalReport<T>&                   report,
                         const CovarianceMatrixFactored<T, N>& input) -> tl::expected<void, Errors>
{
  CovarianceMatrixFactored<T, N> moment{};
  auto                           status = InverseFactorsFromFactors(moment, report, input);
  if (!status)
  {
    return status;
  }
  return RootFromMoment(output, report, moment);
}
/// \brief Canonical physical root from full information storage.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] output Canonical moment root.
/// \param[in,out] report Diagnostics.
/// \param[in] input Proper full information matrix.
template <typename T, sint32 N>
auto RootFromInformation(Matrix<T, N, N, true>&            output,
                         NumericalReport<T>&               report,
                         const CovarianceMatrixFull<T, N>& input) -> tl::expected<void, Errors>
{
  CovarianceMatrixFactored<T, N> factors{};
  auto                           status = FactoredFromFull(factors, report, input);
  if (!status)
  {
    return status;
  }
  return RootFromInformation(output, report, factors);
}
/// \brief Decode y,Y by triangular solves and factor-only inverse conversion, atomically.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] x Physical mean, unchanged on failure.
/// \param[out] p Moment factors, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] y Information vector; never an angular state.
/// \param[in] information Information factors.
/// \param[in] options Recovery limits after strict prior validation.
template <typename T, sint32 N>
auto MomentFromInformation(Vector<T, N>&                         x,
                           CovarianceMatrixFactored<T, N>&       p,
                           NumericalReport<T>&                   report,
                           const Vector<T, N>&                   y,
                           const CovarianceMatrixFactored<T, N>& information,
                           const NumericalOptions<T>&            options = {}) -> tl::expected<void, Errors>
{
  report.domain                                = NumericalDomain::moment;
  const uint32                   repairsBefore = report.accepted;
  CovarianceMatrixFactored<T, N> candidateP{};
  auto                           status = InverseFactorsFromFactors(candidateP, report, information, options);
  if (!status)
  {
    return status;
  }
  Matrix<T, N, 1, true> intermediate{};
  status = information.U().solve_checked(intermediate, report, y);
  if (!status)
  {
    return status;
  }
  for (sint32 i = 0; i < N; ++i)
  {
    intermediate.at_unsafe(i, 0) /= information.D().at_unsafe(i);
    if (!std::isfinite(intermediate.at_unsafe(i, 0)))
    {
      return report.reject(NumericalStage::conversion, Errors::nonfinite_arithmetic);
    }
  }
  Matrix<T, N, 1, true> candidateX{};
  status = information.U().transpose().solve_checked(candidateX, report, intermediate);
  if (!status)
  {
    return status;
  }
  if (report.accepted > repairsBefore)
  {
    Vector<T, N> coherentX{};
    status = VectorFromFactorProduct(coherentX, report, y, candidateP);
    if (!status)
    {
      return status;
    }
    candidateX = coherentX;
  }
  x                = Vector<T, N>{candidateX};
  p                = candidateP;
  report.committed = true;
  return {};
}
/// \brief Encode a proper moment pair coherently using factor-only inverse and factor products.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] y Information vector, unchanged on failure.
/// \param[out] information Information factors, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] x Physical mean.
/// \param[in] p Proper moment factors.
/// \param[in] options Recovery limits after strict prior validation.
template <typename T, sint32 N>
auto InformationFromMoment(Vector<T, N>&                         y,
                           CovarianceMatrixFactored<T, N>&       information,
                           NumericalReport<T>&                   report,
                           const Vector<T, N>&                   x,
                           const CovarianceMatrixFactored<T, N>& p,
                           const NumericalOptions<T>&            options = {}) -> tl::expected<void, Errors>
{
  report.domain = NumericalDomain::information;
  CovarianceMatrixFactored<T, N> candidateInformation{};
  auto                           status = InverseFactorsFromFactors(candidateInformation, report, p, options);
  if (!status)
  {
    return status;
  }
  Vector<T, N> candidateY{};
  status = VectorFromFactorProduct(candidateY, report, x, candidateInformation);
  if (!status)
  {
    return status;
  }
  y                = candidateY;
  information      = candidateInformation;
  report.committed = true;
  return {};
}
/// \brief Full-policy atomic representation conversion using the same checked factor kernels.
/// \tparam ToInformation Select encoding or decoding.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] outputVector Converted vector.
/// \param[out] outputMatrix Converted full covariance or information matrix.
/// \param[in,out] report Diagnostics.
/// \param[in] inputVector Source vector.
/// \param[in] inputMatrix Proper source matrix.
/// \param[in] options Recovery limits after strict prior validation.
template <bool ToInformation, typename T, sint32 N>
auto ConvertFullRepresentation(Vector<T, N>&                     outputVector,
                               CovarianceMatrixFull<T, N>&       outputMatrix,
                               NumericalReport<T>&               report,
                               const Vector<T, N>&               inputVector,
                               const CovarianceMatrixFull<T, N>& inputMatrix,
                               const NumericalOptions<T>&        options) -> tl::expected<void, Errors>
{
  CovarianceMatrixFactored<T, N> input{};
  CovarianceMatrixFactored<T, N> output{};
  auto                           status = FactoredFromFull(input, report, inputMatrix);
  if (!status)
  {
    return status;
  }
  Vector<T, N> candidateVector{};
  if constexpr (ToInformation)
  {
    status = InformationFromMoment(candidateVector, output, report, inputVector, input, options);
  }
  else
  {
    status = MomentFromInformation(candidateVector, output, report, inputVector, input, options);
  }
  if (!status)
  {
    return status;
  }
  CovarianceMatrixFull<T, N> candidateMatrix{};
  status = FullFromFactored(candidateMatrix, report, output);
  if (!status)
  {
    return status;
  }
  outputVector     = candidateVector;
  outputMatrix     = candidateMatrix;
  report.committed = true;
  return {};
}
/// \brief Encode full physical moments atomically.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] y Information vector.
/// \param[out] information Information matrix.
/// \param[in,out] report Diagnostics.
/// \param[in] x Physical mean.
/// \param[in] p Proper covariance.
/// \param[in] options Recovery limits.
template <typename T, sint32 N>
auto InformationFromMoment(Vector<T, N>&                     y,
                           CovarianceMatrixFull<T, N>&       information,
                           NumericalReport<T>&               report,
                           const Vector<T, N>&               x,
                           const CovarianceMatrixFull<T, N>& p,
                           const NumericalOptions<T>&        options = {}) -> tl::expected<void, Errors>
{
  return ConvertFullRepresentation<true>(y, information, report, x, p, options);
}
/// \brief Decode full information storage atomically.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \param[out] x Physical mean.
/// \param[out] p Physical covariance.
/// \param[in,out] report Diagnostics.
/// \param[in] y Information vector.
/// \param[in] information Proper information matrix.
/// \param[in] options Recovery limits.
template <typename T, sint32 N>
auto MomentFromInformation(Vector<T, N>&                     x,
                           CovarianceMatrixFull<T, N>&       p,
                           NumericalReport<T>&               report,
                           const Vector<T, N>&               y,
                           const CovarianceMatrixFull<T, N>& information,
                           const NumericalOptions<T>&        options = {}) -> tl::expected<void, Errors>
{
  return ConvertFullRepresentation<false>(x, p, report, y, information, options);
}
} // namespace conversions
} // namespace math
} // namespace tracking
#endif
