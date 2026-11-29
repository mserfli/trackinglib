#ifndef A8C41012_EC12_4BD8_A573_BEBC0A93EDFC
#define A8C41012_EC12_4BD8_A573_BEBC0A93EDFC

#include "filter/unscented_information_filter.h"

#include <cmath>

namespace tracking::filter
{
template <typename CovarianceMatrixPolicy_>
auto UnscentedInformationFilter<CovarianceMatrixPolicy_>::TryCreate(const Settings& settings)
    -> tl::expected<UnscentedInformationFilter, math::Errors>
{
  if (!std::isfinite(settings.alpha) || settings.alpha <= value_type{0} || !std::isfinite(settings.beta) ||
      !std::isfinite(settings.kappa))
  {
    return tl::unexpected<math::Errors>{math::Errors::invalid_transform_settings};
  }
  UnscentedInformationFilter result{};
  result._settings = settings;
  return result;
}

template <typename CovarianceMatrixPolicy_>
auto UnscentedInformationFilter<CovarianceMatrixPolicy_>::settings() const -> const Settings&
{
  return _settings;
}
} // namespace tracking::filter

#endif // A8C41012_EC12_4BD8_A573_BEBC0A93EDFC
