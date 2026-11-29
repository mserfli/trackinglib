#ifndef EA3E69E6_084C_4072_B916_638D29AFF208
#define EA3E69E6_084C_4072_B916_638D29AFF208

#include "base/first_include.h" // IWYU pragma: keep
#include "filter/unscented_transform.h"

namespace tracking
{
namespace filter
{
/// \brief Scaled unscented covariance filter; implementation follows the integration design.
/// \tparam CovarianceMatrixPolicy_ Full or native UDU storage policy
template <typename CovarianceMatrixPolicy_>
class UnscentedKalmanFilter
{
public:
  using value_type                     = typename CovarianceMatrixPolicy_::value_type;
  static constexpr bool is_information = false;
  using Settings                       = unscented::Settings<value_type>;
  /// \brief Construct the default alpha=1, beta=2, kappa=0 transform.
  UnscentedKalmanFilter() = default;
  /// \brief Construct validated transform settings; dimension bounds are checked at use.
  /// \param[in] settings Transform settings.
  static auto TryCreate(const Settings& settings) -> tl::expected<UnscentedKalmanFilter, math::Errors>;
  /// \brief Immutable transform settings.
  [[nodiscard]] auto settings() const -> const Settings&;

private:
  Settings _settings{};
};
} // namespace filter
} // namespace tracking

#endif // EA3E69E6_084C_4072_B916_638D29AFF208
