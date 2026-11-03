#ifndef TRACKINGLIB_UNSCENTED_TRANSFORM_H
#define TRACKINGLIB_UNSCENTED_TRANSFORM_H
#include "base/first_include.h" // IWYU pragma: keep
#include "math/linalg/conversions/checked_representation_conversions.h"
#include "math/linalg/diagonal_matrix.hpp" // IWYU pragma: keep -- Weight storage definitions.
#include "math/linalg/matrix.hpp"          // IWYU pragma: keep -- Fixed-size clouds.
#include "math/linalg/vector.hpp"          // IWYU pragma: keep -- Moment storage.
#include <array>
#include <cmath>
namespace tracking
{
namespace filter
{
namespace unscented
{
/// \brief Transform settings, validated at the actual (possibly augmented) dimension.
/// \tparam T Floating point scalar.
template <typename T>
struct Settings
{
  T alpha{1};
  T beta{2};
  T kappa{0};
};
/// \brief Validated immutable mean/covariance weights; negative central covariance weights are supported.
/// \tparam T Floating point scalar.
/// \tparam Dimension Actual transform dimension, including zero-variance augmented columns.
template <typename T, sint32 Dimension>
class Weights
{
public:
  static_assert(Dimension > 0, "Transform dimension must be positive");
  /// \brief Validate settings and every resulting arithmetic value.
  /// \param[in] settings Transform parameters.
  static auto TryCreate(const Settings<T>& settings = {}) -> tl::expected<Weights, math::Errors>
  {
    const T n            = static_cast<T>(Dimension);
    const T alphaSquared = settings.alpha * settings.alpha;
    const T scale        = alphaSquared * (n + settings.kappa);
    if (!std::isfinite(settings.alpha) || !std::isfinite(settings.beta) || !std::isfinite(settings.kappa) ||
        settings.alpha <= T{0} || !std::isfinite(alphaSquared) || !std::isfinite(scale) || scale <= T{0})
    {
      return tl::unexpected<math::Errors>{math::Errors::invalid_transform_settings};
    }
    Weights result{};
    result._scale             = scale;
    result._meanCentral       = T{1} - n / scale;
    result._covarianceCentral = result._meanCentral + (T{1} - alphaSquared + settings.beta);
    result._other             = (T{1} / scale) / T{2};
    if (!std::isfinite(result._meanCentral) || !std::isfinite(result._covarianceCentral) || !std::isfinite(result._other))
    {
      return tl::unexpected<math::Errors>{math::Errors::invalid_transform_settings};
    }
    return result;
  }
  /// \brief Scaling n+lambda, before its square root.
  [[nodiscard]] auto scale() const -> T { return _scale; }
  /// \brief Weight for a mean column.
  /// \param[in] index Sigma column (zero is the central column).
  [[nodiscard]] auto mean(sint32 index) const -> T { return index == 0 ? _meanCentral : _other; }
  /// \brief Weight for a covariance column.
  /// \param[in] index Sigma column (zero is the central column).
  [[nodiscard]] auto covariance(sint32 index) const -> T { return index == 0 ? _covarianceCentral : _other; }
  /// \brief Covariance weights in existing diagonal storage.
  [[nodiscard]] auto diagonal() const -> math::DiagonalMatrix<T, 2 * Dimension + 1>
  {
    math::DiagonalMatrix<T, 2 * Dimension + 1> result{};
    for (sint32 i = 0; i < 2 * Dimension + 1; ++i)
    {
      result.at_unsafe(i) = covariance(i);
    }
    return result;
  }

private:
  Weights() = default;
  T _scale{};
  T _meanCentral{};
  T _covarianceCentral{};
  T _other{};
};
/// \brief Fixed cloud with the central point followed by positive and negative root columns.
/// \tparam T Scalar.
/// \tparam Rows Output dimension.
/// \tparam Dimension Transform dimension.
template <typename T, sint32 Rows, sint32 Dimension>
using Cloud = math::Matrix<T, Rows, 2 * Dimension + 1, true>;

/// \brief Generate sigma points without state mutation; zero root columns remain duplicated.
/// \tparam T Scalar.
/// \tparam Dimension Transform dimension.
/// \param[out] output Sigma cloud, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] mean Nominal joint state.
/// \param[in] root Canonical joint root; callers validate proper state priors separately.
/// \param[in] weights Dimension-validated weights.
template <typename T, sint32 Dimension>
auto SigmaFromRoot(Cloud<T, Dimension, Dimension>&                    output,
                   math::NumericalReport<T>&                          report,
                   const math::Vector<T, Dimension>&                  mean,
                   const math::Matrix<T, Dimension, Dimension, true>& root,
                   const Weights<T, Dimension>&                       weights) -> tl::expected<void, math::Errors>
{
  Cloud<T, Dimension, Dimension> candidate{};
  const T                        scaling = std::sqrt(weights.scale());
  for (sint32 i = 0; i < Dimension; ++i)
  {
    if (!std::isfinite(mean.at_unsafe(i)))
    {
      return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_input);
    }
    candidate.at_unsafe(i, 0) = mean.at_unsafe(i);
    for (sint32 j = 0; j < Dimension; ++j)
    {
      if (!std::isfinite(root.at_unsafe(i, j)))
      {
        return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_input);
      }
      const T delta    = scaling * root.at_unsafe(i, j);
      const T positive = mean.at_unsafe(i) + delta;
      const T negative = mean.at_unsafe(i) - delta;
      if (!std::isfinite(positive) || !std::isfinite(negative))
      {
        return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_arithmetic);
      }
      candidate.at_unsafe(i, j + 1)             = positive;
      candidate.at_unsafe(i, j + 1 + Dimension) = negative;
    }
  }
  output           = candidate;
  report.committed = true;
  return {};
}
/// \brief Generate a state cloud from a proper full or factored moment prior.
/// \tparam T Scalar.
/// \tparam Dimension Physical state dimension.
/// \tparam Covariance Existing covariance storage type.
/// \param[out] output Sigma cloud.
/// \param[in,out] report Diagnostics.
/// \param[in] mean Physical state, with unwrapped headings and signed speed.
/// \param[in] covariance Proper covariance, validated strictly.
/// \param[in] weights Dimension-validated weights.
template <typename T, sint32 Dimension, typename Covariance>
auto SigmaFromMoment(Cloud<T, Dimension, Dimension>&   output,
                     math::NumericalReport<T>&         report,
                     const math::Vector<T, Dimension>& mean,
                     const Covariance&                 covariance,
                     const Weights<T, Dimension>&      weights) -> tl::expected<void, math::Errors>
{
  math::Matrix<T, Dimension, Dimension, true> root{};
  auto                                        status = math::conversions::RootFromMoment(root, report, covariance);
  if (!status)
  {
    return status;
  }
  return SigmaFromRoot(output, report, mean, root, weights);
}
namespace detail
{
/// \brief Compute one local-chart mean before producing any output deviations.
/// \tparam T Scalar.
/// \tparam Rows Output rows.
/// \tparam Dimension Transform dimension.
/// \param[out] output Candidate scalar mean.
/// \param[in,out] report Diagnostics.
/// \param[in] points Cloud.
/// \param[in] weights Transform weights.
/// \param[in] row Cloud row.
/// \param[in] angular Concrete observation angle flag.
template <typename T, sint32 Rows, sint32 Dimension>
auto rowMean(T&                               output,
             math::NumericalReport<T>&        report,
             const Cloud<T, Rows, Dimension>& points,
             const Weights<T, Dimension>&     weights,
             sint32                           row,
             bool                             angular) -> tl::expected<void, math::Errors>
{
  const T pi     = std::acos(T{-1});
  const T period = T{2} * pi;
  const T anchor = points.at_unsafe(row, 0);
  T       value{};
  for (sint32 k = 0; k < 2 * Dimension + 1; ++k)
  {
    const T point = points.at_unsafe(row, k);
    if (!std::isfinite(point))
    {
      return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_input);
    }
    const T delta = angular ? std::remainder(point - anchor, period) : point;
    if (!std::isfinite(delta))
    {
      return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_arithmetic);
    }
    if (angular && std::abs(delta) >= pi / T{2})
    {
      return report.reject(math::NumericalStage::transform, math::Errors::ambiguous_angular_chart);
    }
    value += weights.mean(k) * delta;
  }
  if (!std::isfinite(value))
  {
    return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_arithmetic);
  }
  if (angular && std::abs(value) >= pi / T{2})
  {
    return report.reject(math::NumericalStage::transform, math::Errors::ambiguous_angular_chart);
  }
  if (angular)
  {
    value = std::remainder(anchor + value, period);
  }
  if (!std::isfinite(value))
  {
    return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_arithmetic);
  }
  output = value;
  return {};
}
/// \brief One signed cross-moment element with positive contributions accumulated first.
/// \tparam T Scalar.
/// \tparam LeftRows Left dimension.
/// \tparam RightRows Right dimension.
/// \tparam Dimension Transform dimension.
/// \param[out] output Candidate element.
/// \param[in,out] report Diagnostics.
/// \param[in] left Left deviations.
/// \param[in] right Right deviations.
/// \param[in] weights Transform weights.
/// \param[in] row Left row.
/// \param[in] col Right row.
template <typename T, sint32 LeftRows, sint32 RightRows, sint32 Dimension>
auto momentElement(T&                                    output,
                   math::NumericalReport<T>&             report,
                   const Cloud<T, LeftRows, Dimension>&  left,
                   const Cloud<T, RightRows, Dimension>& right,
                   const Weights<T, Dimension>&          weights,
                   sint32                                row,
                   sint32                                col) -> tl::expected<void, math::Errors>
{
  T value{};
  for (sint32 pass = 0; pass < 2; ++pass)
  {
    for (sint32 k = 0; k < 2 * Dimension + 1; ++k)
    {
      if (!std::isfinite(left.at_unsafe(row, k)) || !std::isfinite(right.at_unsafe(col, k)))
      {
        return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_input);
      }
      const T weight = weights.covariance(k);
      if ((pass == 0 && weight >= T{0}) || (pass == 1 && weight < T{0}))
      {
        value += (left.at_unsafe(row, k) * right.at_unsafe(col, k)) * weight;
      }
    }
  }
  if (!std::isfinite(value))
  {
    return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_arithmetic);
  }
  output = value;
  return {};
}
} // namespace detail
/// \brief Compute local-chart means and deviations; only concrete observation angles are marked.
/// \tparam T Scalar.
/// \tparam Rows Transformed dimension.
/// \tparam Dimension Original transform dimension.
/// \param[out] mean Mean, unchanged on failure.
/// \param[out] deviations Wrapped observation or ordinary state deviations, unchanged on failure.
/// \param[in,out] report Diagnostics.
/// \param[in] points Transformed cloud.
/// \param[in] weights Transform weights.
/// \param[in] angular Per-row concrete-observation angle flags; state headings remain unwrapped.
/// \note All angular points and the weighted mean must lie strictly within pi/2 of the central anchor.
template <typename T, sint32 Rows, sint32 Dimension>
auto MeanAndDeviations(math::Vector<T, Rows>&                                  mean,
                       Cloud<T, Rows, Dimension>&                              deviations,
                       math::NumericalReport<T>&                               report,
                       const Cloud<T, Rows, Dimension>&                        points,
                       const Weights<T, Dimension>&                            weights,
                       const std::array<bool, static_cast<std::size_t>(Rows)>& angular = {}) -> tl::expected<void, math::Errors>
{
  const T                   pi     = std::acos(T{-1});
  const T                   period = T{2} * pi;
  math::Vector<T, Rows>     candidateMean{};
  Cloud<T, Rows, Dimension> candidateDeviations{};
  for (sint32 row = 0; row < Rows; ++row)
  {
    const bool isAngle = angular.at(static_cast<std::size_t>(row));
    T          value{};
    auto       status = detail::rowMean(value, report, points, weights, row, isAngle);
    if (!status)
    {
      return status;
    }
    candidateMean.at_unsafe(row) = value;
    for (sint32 k = 0; k < 2 * Dimension + 1; ++k)
    {
      T delta = points.at_unsafe(row, k) - value;
      if (isAngle)
      {
        delta = std::remainder(delta, period);
      }
      if (!std::isfinite(delta))
      {
        return report.reject(math::NumericalStage::transform, math::Errors::nonfinite_arithmetic);
      }
      candidateDeviations.at_unsafe(row, k) = delta;
    }
  }
  mean             = candidateMean;
  deviations       = candidateDeviations;
  report.committed = true;
  return {};
}
/// \brief Rectangular weighted moment, usable for covariance, cross covariance and residuals.
/// \tparam T Scalar.
/// \tparam LeftRows Left transformed dimension.
/// \tparam RightRows Right transformed dimension.
/// \tparam Dimension Original transform dimension.
/// \param[out] output Moment, unchanged on error.
/// \param[in,out] report Diagnostics.
/// \param[in] left Left deviations.
/// \param[in] right Right deviations.
/// \param[in] weights Transform weights.
template <typename T, sint32 LeftRows, sint32 RightRows, sint32 Dimension>
auto CrossMoment(math::Matrix<T, LeftRows, RightRows, true>& output,
                 math::NumericalReport<T>&                   report,
                 const Cloud<T, LeftRows, Dimension>&        left,
                 const Cloud<T, RightRows, Dimension>&       right,
                 const Weights<T, Dimension>&                weights) -> tl::expected<void, math::Errors>
{
  math::Matrix<T, LeftRows, RightRows, true> candidate{};
  for (sint32 i = 0; i < LeftRows; ++i)
  {
    for (sint32 j = 0; j < RightRows; ++j)
    {
      auto status = detail::momentElement(candidate.at_unsafe(i, j), report, left, right, weights, i, j);
      if (!status)
      {
        return status;
      }
    }
  }
  output           = candidate;
  report.committed = true;
  return {};
}
} // namespace unscented
} // namespace filter
} // namespace tracking
#endif
