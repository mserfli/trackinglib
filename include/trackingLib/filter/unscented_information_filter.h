#ifndef E0DA99A1_B69D_497E_9BBB_B0A566F857E3
#define E0DA99A1_B69D_497E_9BBB_B0A566F857E3

#include "base/first_include.h" // IWYU pragma: keep
#include "filter/unscented_transform.h"

namespace tracking
{
namespace filter
{
/// \brief Scaled unscented information filter; implementation follows the integration design.
/// \tparam CovarianceMatrixPolicy_ Full or native UDU storage policy
template <typename CovarianceMatrixPolicy_>
class UnscentedInformationFilter
{
public:
  using value_type                     = typename CovarianceMatrixPolicy_::value_type;
  static constexpr bool is_information = true;
  using Settings                       = unscented::Settings<value_type>;
  /// \brief Construct the default alpha=1, beta=2, kappa=0 transform.
  UnscentedInformationFilter() = default;
  /// \brief Construct validated transform settings; dimension bounds are checked at use.
  /// \param[in] settings Transform settings.
  static auto TryCreate(const Settings& settings) -> tl::expected<UnscentedInformationFilter, math::Errors>;
  /// \brief Immutable transform settings.
  [[nodiscard]] auto settings() const -> const Settings&;

private:
  Settings _settings{};
};
} // namespace filter
} // namespace tracking

#endif // E0DA99A1_B69D_497E_9BBB_B0A566F857E3
