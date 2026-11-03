#ifndef AD237274_32FC_44B9_8977_84F38BE2F8CB
#define AD237274_32FC_44B9_8977_84F38BE2F8CB

#include "base/first_include.h" // IWYU pragma: keep

namespace tracking
{
namespace filter
{
/// \brief Scaled unscented covariance filter; implementation follows the integration design.
/// \tparam CovarianceMatrixPolicy_ Full or native UDU storage policy
template <typename CovarianceMatrixPolicy_>
class UnscentedKalmanFilter;
} // namespace filter
} // namespace tracking

#endif // AD237274_32FC_44B9_8977_84F38BE2F8CB
