#ifndef B4BE7B4E_F016_4EA9_8FC4_0BFD8B474ACC
#define B4BE7B4E_F016_4EA9_8FC4_0BFD8B474ACC

#include "filter/unscented_kalman_filter.h"

#include <cmath>

namespace tracking::filter
{
template <typename CovarianceMatrixPolicy_>
auto UnscentedKalmanFilter<CovarianceMatrixPolicy_>::TryCreate(const Settings& settings)
    -> tl::expected<UnscentedKalmanFilter, math::Errors>
{
  if (!std::isfinite(settings.alpha) || settings.alpha <= value_type{0} || !std::isfinite(settings.beta) ||
      !std::isfinite(settings.kappa))
  {
    return tl::unexpected<math::Errors>{math::Errors::invalid_transform_settings};
  }
  UnscentedKalmanFilter result{};
  result._settings = settings;
  return result;
}

template <typename CovarianceMatrixPolicy_>
auto UnscentedKalmanFilter<CovarianceMatrixPolicy_>::settings() const -> const Settings&
{
  return _settings;
}
} // namespace tracking::filter

#endif // B4BE7B4E_F016_4EA9_8FC4_0BFD8B474ACC
