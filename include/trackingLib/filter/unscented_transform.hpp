#ifndef B89EE1C8_5633_4702_BFE8_CB75BA1A8BA0
#define B89EE1C8_5633_4702_BFE8_CB75BA1A8BA0

#include "filter/unscented_transform.h"

#include "math/linalg/diagonal_matrix.hpp"   // IWYU pragma: keep
#include "math/linalg/matrix.hpp"            // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp" // IWYU pragma: keep
#include "math/linalg/vector.hpp"            // IWYU pragma: keep
#include <cmath>

namespace tracking
{
namespace filter
{
namespace unscented
{
template <typename T, sint32 SamplingDimension>
auto Weights<T, SamplingDimension>::TryCreate(const Settings<T>& settings) -> tl::expected<Weights, math::Errors>
{
  const T n            = static_cast<T>(SamplingDimension);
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

template <typename T, sint32 SamplingDimension>
auto Weights<T, SamplingDimension>::scale() const -> T
{
  return _scale;
}

template <typename T, sint32 SamplingDimension>
auto Weights<T, SamplingDimension>::mean(sint32 index) const -> T
{
  return index == 0 ? _meanCentral : _other;
}

template <typename T, sint32 SamplingDimension>
auto Weights<T, SamplingDimension>::covariance(sint32 index) const -> T
{
  return index == 0 ? _covarianceCentral : _other;
}

template <typename T, sint32 SamplingDimension>
auto Weights<T, SamplingDimension>::diagonal() const -> math::DiagonalMatrix<T, 2 * SamplingDimension + 1>
{
  math::DiagonalMatrix<T, 2 * SamplingDimension + 1> result{};
  for (sint32 i = 0; i < 2 * SamplingDimension + 1; ++i)
  {
    result.at_unsafe(i) = covariance(i);
  }
  return result;
}

template <typename T, sint32 SamplingDimension>
auto SigmaPointsFromCovarianceRoot(SigmaPointSet<T, SamplingDimension, SamplingDimension>&            output,
                                   const math::Vector<T, SamplingDimension>&                          mean,
                                   const math::Matrix<T, SamplingDimension, SamplingDimension, true>& root,
                                   const Weights<T, SamplingDimension>&                               weights) -> bool
{
  SigmaPointSet<T, SamplingDimension, SamplingDimension> candidate{};
  const T                                                scaling = std::sqrt(weights.scale());
  for (sint32 i = 0; i < SamplingDimension; ++i)
  {
    if (!std::isfinite(mean.at_unsafe(i)))
    {
      return false;
    }
    candidate.at_unsafe(i, 0) = mean.at_unsafe(i);
    for (sint32 j = 0; j < SamplingDimension; ++j)
    {
      if (!std::isfinite(root.at_unsafe(i, j)))
      {
        return false;
      }
      const T delta    = scaling * root.at_unsafe(i, j);
      const T positive = mean.at_unsafe(i) + delta;
      const T negative = mean.at_unsafe(i) - delta;
      if (!std::isfinite(positive) || !std::isfinite(negative))
      {
        return false;
      }
      candidate.at_unsafe(i, j + 1)                     = positive;
      candidate.at_unsafe(i, j + 1 + SamplingDimension) = negative;
    }
  }
  output = candidate;
  return true;
}
template <typename T, sint32 SamplingDimension, typename Covariance>
auto SigmaPointsFromCovariance(SigmaPointSet<T, SamplingDimension, SamplingDimension>& output,
                               const math::Vector<T, SamplingDimension>&               mean,
                               const Covariance&                                       covariance,
                               const Weights<T, SamplingDimension>&                    weights) -> bool
{
  const auto root = covariance.root();
  if (!root)
  {
    return false;
  }
  return SigmaPointsFromCovarianceRoot(output, mean, *root, weights);
}
namespace detail
{
/// \brief Compute one local-chart mean before producing any output deviations.
/// \tparam T Scalar.
/// \tparam ValueDimension Output rows.
/// \tparam SamplingDimension Transform dimension.
/// \param[out] output Candidate scalar mean.
/// \param[in] points SigmaPointSet.
/// \param[in] weights Transform weights.
/// \param[in] row SigmaPointSet row.
/// \param[in] angular Concrete observation angle flag.
template <typename T, sint32 ValueDimension, sint32 SamplingDimension>
auto rowMean(T&                                                         output,
             const SigmaPointSet<T, ValueDimension, SamplingDimension>& points,
             const Weights<T, SamplingDimension>&                       weights,
             sint32                                                     row,
             bool                                                       angular) -> bool
{
  const T pi     = std::acos(T{-1});
  const T period = T{2} * pi;
  const T anchor = points.at_unsafe(row, 0);
  T       value{};
  for (sint32 k = 0; k < 2 * SamplingDimension + 1; ++k)
  {
    const T point = points.at_unsafe(row, k);
    if (!std::isfinite(point))
    {
      return false;
    }
    const T delta = angular ? std::remainder(point - anchor, period) : point;
    if (!std::isfinite(delta))
    {
      return false;
    }
    if (angular && std::abs(delta) >= pi / T{2})
    {
      return false;
    }
    value += weights.mean(k) * delta;
  }
  if (!std::isfinite(value))
  {
    return false;
  }
  if (angular && std::abs(value) >= pi / T{2})
  {
    return false;
  }
  if (angular)
  {
    value = std::remainder(anchor + value, period);
  }
  if (!std::isfinite(value))
  {
    return false;
  }
  output = value;
  return true;
}
/// \brief One signed cross-moment element with positive contributions accumulated first.
/// \tparam T Scalar.
/// \tparam LeftValueDimension Left dimension.
/// \tparam RightValueDimension Right dimension.
/// \tparam SamplingDimension Transform dimension.
/// \param[out] output Candidate element.
/// \param[in] left Left deviations.
/// \param[in] right Right deviations.
/// \param[in] weights Transform weights.
/// \param[in] row Left row.
/// \param[in] col Right row.
template <typename T, sint32 LeftValueDimension, sint32 RightValueDimension, sint32 SamplingDimension>
auto momentElement(T&                                                              output,
                   const SigmaPointSet<T, LeftValueDimension, SamplingDimension>&  left,
                   const SigmaPointSet<T, RightValueDimension, SamplingDimension>& right,
                   const Weights<T, SamplingDimension>&                            weights,
                   sint32                                                          row,
                   sint32                                                          col) -> bool
{
  T value{};
  for (sint32 pass = 0; pass < 2; ++pass)
  {
    for (sint32 k = 0; k < 2 * SamplingDimension + 1; ++k)
    {
      if (!std::isfinite(left.at_unsafe(row, k)) || !std::isfinite(right.at_unsafe(col, k)))
      {
        return false;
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
    return false;
  }
  output = value;
  return true;
}
} // namespace detail
template <typename T, sint32 ValueDimension, sint32 SamplingDimension>
auto MeanAndDeviations(math::Vector<T, ValueDimension>&                                  mean,
                       SigmaPointDeviations<T, ValueDimension, SamplingDimension>&       deviations,
                       const SigmaPointSet<T, ValueDimension, SamplingDimension>&        points,
                       const Weights<T, SamplingDimension>&                              weights,
                       const std::array<bool, static_cast<std::size_t>(ValueDimension)>& angular) -> bool
{
  const T                                             pi     = std::acos(T{-1});
  const T                                             period = T{2} * pi;
  math::Vector<T, ValueDimension>                     candidateMean{};
  SigmaPointSet<T, ValueDimension, SamplingDimension> candidateDeviations{};
  for (sint32 row = 0; row < ValueDimension; ++row)
  {
    const bool isAngle = angular.at(static_cast<std::size_t>(row));
    T          value{};
    auto       status = detail::rowMean(value, points, weights, row, isAngle);
    if (!status)
    {
      return status;
    }
    candidateMean.at_unsafe(row) = value;
    for (sint32 k = 0; k < 2 * SamplingDimension + 1; ++k)
    {
      T delta = points.at_unsafe(row, k) - value;
      if (isAngle)
      {
        delta = std::remainder(delta, period);
      }
      if (!std::isfinite(delta))
      {
        return false;
      }
      candidateDeviations.at_unsafe(row, k) = delta;
    }
  }
  mean       = candidateMean;
  deviations = candidateDeviations;
  return true;
}
template <typename T, sint32 LeftValueDimension, sint32 RightValueDimension, sint32 SamplingDimension>
auto CrossMoment(math::Matrix<T, LeftValueDimension, RightValueDimension, true>& output,
                 const SigmaPointSet<T, LeftValueDimension, SamplingDimension>&  left,
                 const SigmaPointSet<T, RightValueDimension, SamplingDimension>& right,
                 const Weights<T, SamplingDimension>&                            weights) -> bool
{
  math::Matrix<T, LeftValueDimension, RightValueDimension, true> candidate{};
  for (sint32 i = 0; i < LeftValueDimension; ++i)
  {
    for (sint32 j = 0; j < RightValueDimension; ++j)
    {
      auto status = detail::momentElement(candidate.at_unsafe(i, j), left, right, weights, i, j);
      if (!status)
      {
        return status;
      }
    }
  }
  output = candidate;
  return true;
}
} // namespace unscented
} // namespace filter
} // namespace tracking

#endif // B89EE1C8_5633_4702_BFE8_CB75BA1A8BA0
