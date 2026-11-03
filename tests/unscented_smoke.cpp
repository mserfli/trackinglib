#include "base/atomic_types.h"
#include "filter/unscented_transform.h"
#include "math/linalg/conversions/checked_representation_conversions.h"
#include "math/linalg/covariance_matrix_factored.h"
#include "math/linalg/covariance_matrix_full.h"
#include "math/linalg/numerical_policy.h"
#include "math/linalg/vector.h"
#include <limits>

namespace math = tracking::math;
namespace ut   = tracking::filter::unscented;
namespace cvt  = tracking::math::conversions;

namespace
{
/// \brief Exercise checked public primitives without TEST_BUILD or exceptions.
/// \tparam Covariance Existing full or factored covariance storage.
/// \return Whether strict, conversion and recovery checks pass.
template <typename Covariance>
auto smoke() -> bool
{
  using T                             = typename Covariance::value_type;
  auto                     covariance = Covariance::Identity();
  math::NumericalReport<T> report{};
  const auto               meanResult   = math::Vector<T, 2>::FromList({1, -2});
  const auto               weightResult = ut::Weights<T, 2>::TryCreate();
  if (!meanResult || !weightResult)
  {
    return false;
  }
  ut::Cloud<T, 2, 2> points{};
  if (!ut::SigmaFromMoment(points, report, meanResult.value(), covariance, weightResult.value()))
  {
    return false;
  }
  math::Vector<T, 2> mean{};
  ut::Cloud<T, 2, 2> deviations{};
  if (!ut::MeanAndDeviations(mean, deviations, report, points, weightResult.value()))
  {
    return false;
  }
  if (!covariance.assignWeighted_checked(report, deviations, weightResult->diagonal()))
  {
    return false;
  }
  Covariance         information{};
  math::Vector<T, 2> y{};
  if (!cvt::InformationFromMoment(y, information, report, mean, covariance))
  {
    return false;
  }
  Covariance         decoded{};
  math::Vector<T, 2> decodedMean{};
  if (!cvt::MomentFromInformation(decodedMean, decoded, report, y, information))
  {
    return false;
  }
  const T epsilon = std::numeric_limits<T>::epsilon();
  if (decodedMean.at_unsafe(0) != mean.at_unsafe(0) || report.accepted != 0U)
  {
    return false;
  }
  const auto columnResult = math::Vector<T, 2>::FromList({1, 0});
  if (!columnResult)
  {
    return false;
  }
  covariance = Covariance::Identity();
  report     = {};
  if (covariance.rank1Update_checked(report, -(T{1} + T{8} * epsilon), columnResult.value()))
  {
    return false;
  }
  report = {};
  if (!covariance.rank1Update_checked(report, -(T{1} + T{8} * epsilon), columnResult.value(), {true}))
  {
    return false;
  }
  return report.outcome == math::NumericalOutcome::regularized && report.committed && report.accepted == 1U;
}
} // namespace

/// \brief Instantiate both scalar precisions and storage policies, in production and NDEBUG.
/// \return Zero when every checked path meets its contract.
auto main() -> int
{
  const bool success = smoke<math::CovarianceMatrixFull<float32, 2>>() && smoke<math::CovarianceMatrixFactored<float32, 2>>() &&
                       smoke<math::CovarianceMatrixFull<float64, 2>>() && smoke<math::CovarianceMatrixFactored<float64, 2>>();
  return success ? 0 : 1;
}
